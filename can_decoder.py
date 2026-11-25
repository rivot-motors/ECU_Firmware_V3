"""
RIVOT NX100 Telematics CAN Decoder
Target: TrakMate TMD024 (CAN2, 250 kbps, 11-bit Standard)
Version: 1.0.0 — 2026-11-13

Decodes all 11 CAN frames (0x100-0x10A) broadcast by the
STM32F446 ECU and published by TrakMate TMD024 over MQTT.

MQTT Topic: rivot/<IMEI>/data
Payload key: "bms" (dict of frame_id -> 8-byte hex string) `1234567890"""

import logging
from typing import Dict, Any, List, Optional

logger = logging.getLogger(__name__)


class RivotCanDecoder:

    @staticmethod
    def _hex_to_bytes(hex_str: str) -> bytes:
        """
        FIX 1 (Critical): Wraps bytes.fromhex() in a try/except.
        Without this, a corrupted TrakMate payload raises ValueError
        and crashes the ingestion daemon. Now returns empty bytes
        which triggers the DLC guard in decode_frame() instead.
        """
        if not hex_str:
            return b""
        try:

            return bytes.fromhex(hex_str.strip())
        except ValueError:
            logger.warning("Malformed CAN hex payload dropped: %r", hex_str)
            return b""

    @classmethod
    def decode_frame(cls, can_id_key: str, hex_data: str) -> Dict[str, Any]:
        """
        Decodes a single 8-byte CAN frame.
        can_id_key: "100", "101", ... "10A"  (or "0x100" with prefix)
        hex_data:   "02F3753043030000"
        """
        data = cls._hex_to_bytes(hex_data)
        if len(data) < 8:
            return {"error": f"Invalid DLC {len(data)}, expected 8 bytes", "raw_hex": hex_data}

        try:
            can_id = int(can_id_key, 0) if can_id_key.lower().startswith("0x") else int(can_id_key, 16)
        except ValueError:
            return {"error": f"Invalid CAN ID key: {can_id_key!r}", "raw_hex": hex_data}

        # =====================================================================
        # 0x100: BMS CORE TELEMETRY
        # Byte 0-1: Pack Voltage    (raw * 0.1 V)
        # Byte 2-3: Pack Current    ((raw - 30000) * 0.1 A)  zero = 30000 counts
        # Byte 4:   SOC %           (direct, 0-100)
        # Byte 5:   FET states      (bit0=ChgMOS, bit1=DischgMOS, bit2=Precharge)
        # Byte 6:   BMS Alarm 0     (cell OV/UV bitmask from Daly)
        # Byte 7:   BMS Alarm 1     (temp OT/UT bitmask from Daly)
        # =====================================================================
        if can_id == 0x100:
            v_raw = (data[0] << 8) | data[1]
            i_raw = (data[2] << 8) | data[3]
            return {
                "battery_voltage_v":  round(v_raw * 0.1, 1),
                "pack_current_a":     round((i_raw - 30000) * 0.1, 1),
                "soc_percent":        data[4],
                "bms_charge_mos":     bool(data[5] & 0x01),
                "bms_discharge_mos":  bool(data[5] & 0x02),
                "bms_precharge":      bool(data[5] & 0x04),
                "bms_alarm_byte_0":   f"0x{data[6]:02X}",
                "bms_alarm_byte_1":   f"0x{data[7]:02X}",
            }

        # =====================================================================
        # 0x101: MOTOR & VEHICLE CORE
        # Byte 0-1: Vehicle Speed      (raw * 0.1 km/h)
        # Byte 2-3: Motor RPM          (direct uint16)
        # Byte 4:   Motor Temp         (raw - 40 °C)
        # Byte 5:   Controller FET Temp(raw - 40 °C)
        # Byte 6:   Status Bitfield    (see below)
        #   bits 0-1: Gear  (0=NEUTRAL, 1=DRIVE, 2=REVERSE, 3=SPORT)
        #   bit  2:   Boost Active
        #   bit  3:   Cruise Active
        #   bit  4:   Side Stand Open
        #   bit  5:   Brake Active (unified PA0 switch)
        #   bit  6:   (reserved — Regen Active, always 0 in v3.0)
        #   bit  7:   HV Contactor Closed (hardware PB5 GPIO read)
        # Byte 7:   Controller Fault Code (direct from MC CAN frame)
        # =====================================================================
        elif can_id == 0x101:
            spd_raw  = (data[0] << 8) | data[1]
            rpm_raw  = (data[2] << 8) | data[3]
            status_b6 = data[6]
            gear_map = {0: "NEUTRAL", 1: "DRIVE", 2: "REVERSE", 3: "SPORT"}
            return {
                "speed_kmph":             round(spd_raw * 0.1, 1),
                "motor_rpm":              rpm_raw,
                "motor_temp_c":           data[4] - 40,
                "controller_mos_temp_c":  data[5] - 40,
                "gear":                   gear_map.get(status_b6 & 0x03, "UNKNOWN"),
                "boost_active":           bool(status_b6 & (1 << 2)),
                "cruise_active":          bool(status_b6 & (1 << 3)),
                "side_stand_open":        bool(status_b6 & (1 << 4)),
                "brake_active":           bool(status_b6 & (1 << 5)),
                "regen_active":          bool(status_b6 & (1 << 6)),  
                "contactor_closed":       bool(status_b6 & (1 << 7)),
                "controller_fault_code":  f"0x{data[7]:02X}",
            }

        # =====================================================================
        # 0x102: CAPACITY & TRIP METRICS (500 ms cadence)
        # Byte 0-1: Remaining Capacity Ah  (raw * 0.1)
        # Byte 2-3: Current Trip Distance  (raw * 0.1 km)
        # Byte 4-5: Total Discharged Ah    (raw * 0.1)
        # Byte 6-7: Total Inflow Ah        (raw * 0.1)
        # =====================================================================
        elif can_id == 0x102:
            return {
                "remaining_capacity_ah": round(((data[0] << 8) | data[1]) * 0.1, 1),
                "trip_km":               round(((data[2] << 8) | data[3]) * 0.1, 1),
                "discharged_ah_total":   round(((data[4] << 8) | data[5]) * 0.1, 1),
                "inflow_ah_total":       round(((data[6] << 8) | data[7]) * 0.1, 1),
            }

        # =====================================================================
        # 0x103: CHARGING & REGEN METRICS (500 ms cadence)
        # Byte 0-1: Charger Output Voltage (raw * 0.1 V) — OBC or DCFC
        # Byte 2-3: Charger Output Current (raw * 0.1 A)
        # Byte 4-5: Regen Energy Recovered (direct Wh, uint16)
        # Byte 6-7: Last Completed Trip    (raw * 0.1 km)
        # =====================================================================
        elif can_id == 0x103:
            return {
                "charger_voltage_v":   round(((data[0] << 8) | data[1]) * 0.1, 1),
                "charger_current_a":   round(((data[2] << 8) | data[3]) * 0.1, 1),
                "energy_recovered_wh": (data[4] << 8) | data[5],
                "last_trip_km":        round(((data[6] << 8) | data[7]) * 0.1, 1),
            }

        # =====================================================================
        # 0x104: VEHICLE DYNAMICS, HEALTH & UPTIME (1000 ms cadence)
        # Byte 0-1: Estimated Range DTE    (raw * 0.1 km)
        # Byte 2-3: ECU Uptime             (direct minutes, uint16)
        # Byte 4:   Throttle Position      (direct %, 0-100)
        # Byte 5:   Battery SOH            (direct %, 0-100)
        # Byte 6:   EV State Bitfield
        #   bits 0-1: EV Power State (0=PARK, 1=DRIVE, 2=CHARGING, 3=FAULT)
        #   bits 2-3: Charge Status  (0=UNPLUGGED, 1=PLUGGED, 2=ACTIVE_CHARGING)
        #   bit  4:   Handle Lock    (1=unlocked, 0=locked)
        # Byte 7:   Cell Data Valid  (0x01=live Daly BMS data, 0x00=stale/timeout)
        # =====================================================================
        elif can_id == 0x104:
            dte_raw    = (data[0] << 8) | data[1]
            uptime_raw = (data[2] << 8) | data[3]
            st_b6      = data[6]
            ev_states  = {0: "PARK", 1: "DRIVE", 2: "CHARGING", 3: "FAULT"}
            chg_states = {0: "UNPLUGGED", 1: "PLUGGED", 2: "ACTIVE_CHARGING"}
            return {
                "dte_km":               round(dte_raw * 0.1, 1),
                "uptime_minutes":       uptime_raw,
                "uptime_hours":         round(uptime_raw / 60.0, 1),
                "throttle_percent":     data[4],
                "battery_soh_percent":  data[5],
                "ev_power_state":       ev_states.get(st_b6 & 0x03, "UNKNOWN"),
                "charging_status":      chg_states.get((st_b6 >> 2) & 0x03, "UNKNOWN"),
                "handle_lock_unlocked": bool(st_b6 & (1 << 4)),
                "cell_data_valid":      bool(data[7] == 0x01),
            }

        # =====================================================================
        # 0x105–0x109: CELL VOLTAGES 1–20 (1000 ms cadence)
        # 4 cells per frame, 2 bytes each, Big-Endian, raw value = mV
        # 0xFFFF (65535) = unpopulated cell slot → decoded as None
        #   0x105: Cells  1– 4
        #   0x106: Cells  5– 8
        #   0x107: Cells  9–12
        #   0x108: Cells 13–16
        #   0x109: Cells 17–20
        # =====================================================================
        elif 0x105 <= can_id <= 0x109:
            base_cell = (can_id - 0x105) * 4 + 1
            cells: Dict[str, Optional[int]] = {}
            for c in range(4):
                mv = (data[c * 2] << 8) | data[c * 2 + 1]
                cells[f"cell_{base_cell + c}_mv"] = mv if mv != 0xFFFF else None
            return cells

        # =====================================================================
        # 0x10A: CELLS 21–23 + THERMAL DATA (1000 ms cadence)
        # Byte 0-1: Cell 21 mV  (0xFFFF = unpopulated → None)
        # Byte 2-3: Cell 22 mV
        # Byte 4-5: Cell 23 mV
        # Byte 6:   BMS Min Cell Temp  (raw - 40 °C)
        # Byte 7:   BMS Module Temp    (raw - 40 °C)  [Daly: MOS FET temp]
        # =====================================================================
        elif can_id == 0x10A:
            c21 = (data[0] << 8) | data[1]
            c22 = (data[2] << 8) | data[3]
            c23 = (data[4] << 8) | data[5]
            return {
                "cell_21_mv":           c21 if c21 != 0xFFFF else None,
                "cell_22_mv":           c22 if c22 != 0xFFFF else None,
                "cell_23_mv":           c23 if c23 != 0xFFFF else None,
                "bms_cell_temp_min_c":  data[6] - 40,
                "bms_cell_temp_max_c":  data[7] - 40,
            }

        # Unknown frame — return raw for logging
        return {"raw_hex": hex_data}

    @classmethod
    def decode_packet(cls, bms_dict: Dict[str, str],
                      imei: str = "", timestamp: int = 0) -> Dict[str, Any]:
        """
        Decodes the complete 'bms' dictionary from a TrakMate MQTT packet.

        Args:
            bms_dict:  The 'bms' key from the TrakMate JSON payload.
                       e.g. {"100": "02F3753043030000", "101": "...", ...}
            imei:      Device IMEI for database traceability (pass-through).
            timestamp: Unix timestamp from TrakMate packet (pass-through).

        Returns:
            dict with one key per decoded frame (e.g. "0x100") plus
            "_meta" and "cell_analytics" blocks.
        """
        decoded: Dict[str, Any] = {
            "_meta": {"imei": imei, "timestamp": timestamp}
        }
        all_cells: List[int] = []

        for frame_id, hex_val in bms_dict.items():
            parsed = cls.decode_frame(frame_id, hex_val)
            try:
                can_id_int = int(frame_id, 0) if frame_id.lower().startswith("0x") else int(frame_id, 16)
                out_key = f"0x{can_id_int:03X}"
            except ValueError:
                out_key = str(frame_id)
            decoded[out_key] = parsed

            # Collect active cell voltages for analytics
            if isinstance(parsed, dict):
                for k, v in parsed.items():
                    if k.startswith("cell_") and k.endswith("_mv") and v is not None:
                        all_cells.append(v)

        # Derived analytics for downstream DB / alerting
        if all_cells:
            v_min = min(all_cells)
            v_max = max(all_cells)
            decoded["cell_analytics"] = {
                "active_cell_count": len(all_cells),
                "cell_vmin_mv":      v_min,
                "cell_vmax_mv":      v_max,
                "cell_delta_mv":     v_max - v_min,   # imbalance indicator
                "cell_avg_mv":       round(sum(all_cells) / len(all_cells), 1),
            }

        return decoded


# =============================================================================
# QUICK SELF-TEST — run directly: python can_decoder.py
# =============================================================================
if __name__ == "__main__":
    import pprint

    sample = {
        "100": "02F3753043030000",
        "101": "01A40DAC4B462200",
        "102": "01A4002302100015",
        "103": "02DC006400C8001E",
        "104": "03840078505F0101",
        "105": "0CD00CD20CCF0CD1",
        "106": "0CD00CD10CD30CD0",
        "107": "0CCF0CD00CD20CD1",
        "108": "0CD00CD30CD10CCF",
        "109": "0CD20CD00CD10CD0",
        "10A": "0CD10CD20CD04347",
    }

    result = RivotCanDecoder.decode_packet(
        sample, imei="862755086403033", timestamp=1794197423
    )
    pprint.pprint(result)

