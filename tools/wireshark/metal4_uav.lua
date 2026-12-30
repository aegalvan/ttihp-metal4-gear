-- metal4_uav.lua — Wireshark 4.x / 5.x (Lua 5.5) dissector for Metal Gear USER0 (DLT 147)
-- Decodes the MG4U metadata header (1PPS lock, 60 MHz timestamp, active firmware,
-- MITM mode) and dissects DShot600 (11-bit throttle, telemetry, CRC-4) and SBUS
-- (16 x 11-bit RC channels + flags).
--
-- Pure Lua 5.5 bitwise/tvbuf operations (no legacy Lua 5.1 `bit` library).

local metal4_proto = Proto("metal4_uav", "Metal Gear UAV Telemetry & Wire Layer")

local FW_NAMES = {
    [1] = "MAVLink v2 (UART)",
    [2] = "DroneCAN (CAN-FD)",
    [3] = "DShot600 + SBUS",
}

local MODE_NAMES = {
    [0] = "Pass-Through",
    [1] = "MOD Payload",
    [2] = "Fault Inject",
}

local PROTO_NAMES = {
    [1] = "MAVLink v2",
    [2] = "DroneCAN FD",
    [3] = "DShot600",
    [4] = "SBUS (8E2 Inverted)",
    [5] = "10BASE-T Ethernet",
}

-- Header fields
local f_magic       = ProtoField.string("metal4_uav.magic", "Magic")
local f_version     = ProtoField.uint8("metal4_uav.version", "Version", base.DEC)
local f_fw_id       = ProtoField.uint8("metal4_uav.fw_id", "Active Firmware", base.DEC, FW_NAMES)
local f_mode        = ProtoField.uint8("metal4_uav.mode", "MITM Mode", base.DEC, MODE_NAMES)
local f_flags       = ProtoField.uint8("metal4_uav.flags", "Flags", base.HEX)
local f_flag_pps    = ProtoField.bool("metal4_uav.flags.pps_lock", "1PPS Lock", 8, nil, 0x80)
local f_flag_crc_ok = ProtoField.bool("metal4_uav.flags.crc_ok", "HW CRC Valid", 8, nil, 0x40)
local f_flag_fault  = ProtoField.bool("metal4_uav.flags.fault_inject", "Fault Injected", 8, nil, 0x20)
local f_flag_mod    = ProtoField.bool("metal4_uav.flags.mod_payload", "Payload Modified", 8, nil, 0x10)
local f_proto_id    = ProtoField.uint8("metal4_uav.proto_id", "Wire Protocol", base.DEC, PROTO_NAMES)
local f_meta16      = ProtoField.uint16("metal4_uav.meta16", "Metadata", base.HEX)
local f_timer_cyc   = ProtoField.uint32("metal4_uav.timer_cyc", "HW Timer (60 MHz cyc)", base.DEC)
local f_ts_ns       = ProtoField.uint64("metal4_uav.ts_ns", "Timestamp (ns)", base.DEC)
local f_mode_str    = ProtoField.string("metal4_uav.mode_label", "MITM Mode Label")
local f_raw_pay     = ProtoField.bytes("metal4_uav.payload", "Raw Payload")

-- DShot600 fields
local f_ds_raw      = ProtoField.uint16("metal4_uav.dshot.raw", "DShot600 Frame", base.HEX)
local f_ds_throttle = ProtoField.uint16("metal4_uav.dshot.throttle", "Throttle (11-bit)", base.DEC)
local f_ds_telem    = ProtoField.uint8("metal4_uav.dshot.telemetry", "Telemetry Request", base.DEC)
local f_ds_crc      = ProtoField.uint8("metal4_uav.dshot.crc", "CRC-4", base.HEX)
local f_ds_crc_ok   = ProtoField.bool("metal4_uav.dshot.crc_ok", "DShot CRC-4 Valid")

-- SBUS fields
local f_sb_hdr      = ProtoField.uint8("metal4_uav.sbus.header", "SBUS Header", base.HEX)
local f_sb_ch       = {}
for i = 1, 16 do
    f_sb_ch[i] = ProtoField.uint16(
        string.format("metal4_uav.sbus.ch%d", i),
        string.format("Channel %d (11-bit)", i),
        base.DEC
    )
end
local f_sb_flags    = ProtoField.uint8("metal4_uav.sbus.flags", "SBUS Flags", base.HEX)
local f_sb_ch17     = ProtoField.bool("metal4_uav.sbus.ch17", "Channel 17", 8, nil, 0x01)
local f_sb_ch18     = ProtoField.bool("metal4_uav.sbus.ch18", "Channel 18", 8, nil, 0x02)
local f_sb_lost     = ProtoField.bool("metal4_uav.sbus.frame_lost", "Frame Lost", 8, nil, 0x04)
local f_sb_failsafe = ProtoField.bool("metal4_uav.sbus.failsafe", "Failsafe", 8, nil, 0x08)
local f_sb_ftr      = ProtoField.uint8("metal4_uav.sbus.footer", "SBUS Footer", base.HEX)
local f_sb_par_err  = ProtoField.uint16("metal4_uav.sbus.parity_errors", "8E2 Parity Errors", base.DEC)

metal4_proto.fields = {
    f_magic, f_version, f_fw_id, f_mode, f_flags,
    f_flag_pps, f_flag_crc_ok, f_flag_fault, f_flag_mod,
    f_proto_id, f_meta16, f_timer_cyc, f_ts_ns, f_mode_str, f_raw_pay,
    f_ds_raw, f_ds_throttle, f_ds_telem, f_ds_crc, f_ds_crc_ok,
    f_sb_hdr, f_sb_flags, f_sb_ch17, f_sb_ch18, f_sb_lost, f_sb_failsafe,
    f_sb_ftr, f_sb_par_err,
}
for i = 1, 16 do
    table.insert(metal4_proto.fields, f_sb_ch[i])
end

-- Extract 11-bit LSB-first SBUS channel `idx` (0..15) starting at byte offset `base`
local function read_sbus_ch(tvb, base, idx)
    local bit_pos = idx * 11
    local val = 0
    for b = 0, 10 do
        local byte_off = base + math.floor((bit_pos + b) / 8)
        local bit_in_byte = (bit_pos + b) % 8
        local byte_val = tvb(byte_off, 1):uint()
        local bit_val = (byte_val >> bit_in_byte) & 1
        val = val | (bit_val << b)
    end
    return val
end

function metal4_proto.dissector(tvb, pinfo, tree)
    local total_len = tvb:len()
    if total_len < 24 then
        return 0
    end
    local magic = tvb(0, 4):string()
    if magic ~= "MG4U" then
        return 0
    end

    pinfo.cols.protocol = "METAL4-UAV"

    local fw_id    = tvb(5, 1):uint()
    local mode     = tvb(6, 1):uint()
    local flags    = tvb(7, 1):uint()
    local proto_id = tvb(8, 1):uint()
    local meta16   = tvb(10, 2):uint()

    local subtree = tree:add(metal4_proto, tvb(), "Metal Gear UAV Metadata")
    subtree:add(f_magic, tvb(0, 4))
    subtree:add(f_version, tvb(4, 1))
    subtree:add(f_fw_id, tvb(5, 1))
    subtree:add(f_mode, tvb(6, 1))

    local ft = subtree:add(f_flags, tvb(7, 1))
    ft:add(f_flag_pps, tvb(7, 1))
    ft:add(f_flag_crc_ok, tvb(7, 1))
    ft:add(f_flag_fault, tvb(7, 1))
    ft:add(f_flag_mod, tvb(7, 1))

    subtree:add(f_proto_id, tvb(8, 1))
    subtree:add(f_meta16, tvb(10, 2))
    subtree:add(f_timer_cyc, tvb(12, 4))
    subtree:add(f_ts_ns, tvb(16, 8))

    local mode_txt = MODE_NAMES[mode] or ("MODE " .. tostring(mode))
    local proto_txt = PROTO_NAMES[proto_id] or ("PROTO " .. tostring(proto_id))
    local pps_txt = ((flags & 0x80) ~= 0) and "1PPS=LOCK" or "1PPS=FREE"
    pinfo.cols.info = string.format("%s [%s] %s", proto_txt, mode_txt, pps_txt)

    -- Parse TLVs starting at byte 24
    local off = 24
    while off + 3 <= total_len do
        local tlv_type = tvb(off, 1):uint()
        local tlv_len  = tvb(off + 1, 2):uint()
        off = off + 3
        if off + tlv_len > total_len then
            break
        end
        local val_tvb = tvb(off, tlv_len)
        if tlv_type == 0x01 then
            subtree:add(f_mode_str, val_tvb)
        elseif tlv_type == 0x02 then
            subtree:add(f_raw_pay, val_tvb)
            if proto_id == 3 and tlv_len >= 2 then
                local w = val_tvb(0, 2):uint()
                local throttle = (w >> 5) & 0x7FF
                local telem    = (w >> 4) & 0x1
                local crc_rx   = w & 0xF
                local val12    = (w >> 4) & 0xFFF
                local crc_calc = (val12 ~ (val12 >> 4) ~ (val12 >> 8)) & 0xF
                local crc_ok   = (crc_rx == crc_calc)
                local pct      = (throttle / 2047.0) * 100.0

                local dst = subtree:add(metal4_proto, val_tvb(0, 2), "DShot600 Frame")
                dst:add(f_ds_raw, val_tvb(0, 2))
                dst:add(f_ds_throttle, val_tvb(0, 2), throttle):append_text(string.format(" (%.1f%%)", pct))
                dst:add(f_ds_telem, val_tvb(0, 2), telem)
                dst:add(f_ds_crc, val_tvb(1, 1), crc_rx)
                dst:add(f_ds_crc_ok, crc_ok)
                pinfo.cols.info = string.format(
                    "DShot600 Throttle=%d (%.1f%%) Telem=%d CRC=%s [%s]",
                    throttle, pct, telem, crc_ok and "OK" or "ERR", mode_txt
                )
            elseif proto_id == 4 and tlv_len >= 25 then
                local sbt = subtree:add(metal4_proto, val_tvb(0, 25), "SBUS Frame (100kbaud 8E2 Inverted)")
                sbt:add(f_sb_hdr, val_tvb(0, 1))
                local ch1 = read_sbus_ch(val_tvb, 1, 0)
                local ch2 = read_sbus_ch(val_tvb, 1, 1)
                local ch3 = read_sbus_ch(val_tvb, 1, 2)
                local ch4 = read_sbus_ch(val_tvb, 1, 3)
                local cht = sbt:add(metal4_proto, val_tvb(1, 22), "RC Channels (16 x 11-bit)")
                for i = 1, 16 do
                    local v = read_sbus_ch(val_tvb, 1, i - 1)
                    cht:add(f_sb_ch[i], val_tvb(1, 22), v)
                end
                local flt = sbt:add(f_sb_flags, val_tvb(23, 1))
                flt:add(f_sb_ch17, val_tvb(23, 1))
                flt:add(f_sb_ch18, val_tvb(23, 1))
                flt:add(f_sb_lost, val_tvb(23, 1))
                flt:add(f_sb_failsafe, val_tvb(23, 1))
                sbt:add(f_sb_ftr, val_tvb(24, 1))
                sbt:add(f_sb_par_err, tvb(10, 2), meta16)
                local fl = val_tvb(23, 1):uint()
                pinfo.cols.info = string.format(
                    "SBUS CH1=%d CH2=%d CH3=%d CH4=%d%s [%s]",
                    ch1, ch2, ch3, ch4,
                    ((fl & 0x08) ~= 0) and " FAILSAFE" or "",
                    mode_txt
                )
            elseif proto_id == 1 then
                local crc_s = ((flags & 0x40) ~= 0) and "CRC=OK" or "CRC=BAD"
                pinfo.cols.info = string.format(
                    "MAVLink v2 Meta msgid=%d %s %s [%s]", meta16, crc_s, pps_txt, mode_txt
                )
            elseif proto_id == 2 then
                local crc_s = ((flags & 0x40) ~= 0) and "CRC17=OK" or "CRC17=BAD"
                pinfo.cols.info = string.format(
                    "DroneCAN Meta ID_LO=0x%04X %s %s [%s]", meta16, crc_s, pps_txt, mode_txt
                )
            end
        end
        off = off + tlv_len
    end
    return total_len
end

-- Register directly on USER0 (DLT 147) so zero manual DLT_USER config is needed
local wtap_encap = DissectorTable.get("wtap_encap")
wtap_encap:add(wtap.USER0, metal4_proto)
