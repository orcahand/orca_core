import os
import struct
from DSSClient import DSSClient

# 1. Path to your F28P65x target configuration file (.ccxml)
CCXML_PATH = r"C:\Users\chhud\workspace_v12\tida-010992_robotic_hand_f28p65x_ax12_cpu1_TEST\TMS320F28P650DK9.ccxml"

# Key-value map: keyword -> (hex_address, data_type, description)
# Supported types: "Uint16", "Int16", "Uint32", "Int32", "float32"
MOTOR_VARS = {
    "flagEnableRunAndIdentify": (0x0000AE80, "Uint16",  "WRITE 1 to run motor / 0 to stop"),
    "flagRunIdentAndOnLine":    (0x0000AE81, "Uint16",  "READ status: 1 = motor control active"),
    "flagEnableRestart":        (0x0000AE82, "Uint16",  "WRITE 1 to allow auto-restart after fault"),
    "flagEnableAlignment":      (0x0000AE83, "Uint16",  "WRITE 1 to run rotor alignment"),
    "flagEnableOffsetCalc":     (0x0000AE84, "Uint16",  "WRITE 1 to recalibrate current offsets"),
    "flagClearFaults":          (0x0000AE8C, "Uint16",  "WRITE 1 to clear latched faults"),
    "enableSpeedCtrl":          (0x0000AE8E, "Uint16",  "1 = speed loop enabled"),
    "enableCurrentCtrl":        (0x0000AE8F, "Uint16",  "1 = current loop enabled"),
    "flagInitializeDone":       (0x0000AE90, "Uint16",  "READ status: 1 = controller initialized"),
    "faultMtrNow":              (0x0000AE93, "Uint16",  "READ fault bits right now (0 = no fault)"),
    "faultMtrUse":              (0x0000AE94, "Uint16",  "READ latched fault bits that stopped motor"),
    "motorState":               (0x0000AE99, "Int16",   "READ state machine enum"),
    "operateMode":              (0x0000AE9B, "Int16",   "READ control mode enum"),
    "ISRCount":                 (0x0000AEB6, "Uint32",  "READ control interrupt counter"),
    "VdcBus_V":                 (0x0000AEB8, "float32", "READ DC bus voltage in volts"),
    "I_A_phaseA":               (0x0000AEBA, "float32", "READ phase A current in amps"),
    "I_A_phaseB":               (0x0000AEBC, "float32", "READ phase B current in amps"),
    "I_A_phaseC":               (0x0000AEBE, "float32", "READ phase C current in amps"),
    "Vabc_pu_phaseA":           (0x0000AED8, "float32", "READ phase A voltage command (pu)"),
    "Vabc_pu_phaseB":           (0x0000AEDA, "float32", "READ phase B voltage command (pu)"),
    "Vabc_pu_phaseC":           (0x0000AEDC, "float32", "READ phase C voltage command (pu)"),
    "cmpValue_phaseA":          (0x0000AEDE, "Uint16",  "READ phase A PWM compare value"),
    "cmpValue_phaseB":          (0x0000AEDF, "Uint16",  "READ phase B PWM compare value"),
    "cmpValue_phaseC":          (0x0000AEE0, "Uint16",  "READ phase C PWM compare value"),
    "flagEnablePwm":            (0x0000AEE7, "Uint16",  "READ PWM enable flag (do not force)"),
    "direction":                (0x0000AEEA, "float32", "WRITE rotation direction (1.0 forward / -1.0 reverse)"),
    "speedRef_Hz":              (0x0000AEEC, "float32", "WRITE target speed in Hz"),
    "speed_int_Hz":             (0x0000AEEE, "float32", "READ ramped speed reference in Hz"),
    "speed_Hz":                 (0x0000AEF0, "float32", "READ measured speed in Hz"),
    "speedStart_Hz":            (0x0000AEF4, "float32", "WRITE speed threshold for startup"),
    "speedFilter_Hz":           (0x0000AEFA, "float32", "READ filtered measured speed in Hz"),
    "encNow":                   (0x0000AF04, "Int32",   "READ current encoder count"),
    "angle_pu":                 (0x0000AF0A, "float32", "READ rotor angle (per-unit)"),
    "accelerationMax_Hzps":     (0x0000AF0C, "float32", "WRITE max acceleration in Hz/s"),
    "Is_A":                     (0x0000AF14, "float32", "READ total stator current magnitude (A)"),
    "Vs_V":                     (0x0000AF16, "float32", "READ applied stator voltage magnitude (V)"),
    "Id_set_A":                 (0x0000AF20, "float32", "WRITE d-axis current setpoint in amps"),
    "Iq_set_A":                 (0x0000AF22, "float32", "WRITE q-axis (torque) current setpoint in amps"),
    "IsRef_A":                  (0x0000AF26, "float32", "READ current reference from speed loop (A)"),
    "alignCurrent_A":           (0x0000AF2E, "float32", "WRITE current used during alignment (A)"),
    "startCurrent_A":           (0x0000AF30, "float32", "WRITE current used during startup (A)"),
    "maxCurrent_A":             (0x0000AF32, "float32", "WRITE current limit in amps"),
    "torque_Nm":                (0x0000AF36, "float32", "READ estimated torque in Nm"),
}

def get_word_count(dtype):
    return 2 if dtype in ("float32", "Uint32", "Int32") else 1

def encode_value(val_str, dtype):
    if dtype == "float32":
        return list(struct.unpack('<HH', struct.pack('<f', float(val_str))))
    elif dtype == "Uint32":
        return list(struct.unpack('<HH', struct.pack('<I', int(val_str, 0))))
    elif dtype == "Int32":
        return list(struct.unpack('<HH', struct.pack('<i', int(val_str, 0))))
    elif dtype == "Int16":
        return [struct.unpack('<H', struct.pack('<h', int(val_str, 0)))[0]]
    else:  # Uint16
        return [int(val_str, 0) & 0xFFFF]

def decode_value(words, dtype):
    if dtype == "float32":
        return struct.unpack('<f', struct.pack('<HH', *words))[0]
    elif dtype == "Uint32":
        return struct.unpack('<I', struct.pack('<HH', *words))[0]
    elif dtype == "Int32":
        return struct.unpack('<i', struct.pack('<HH', *words))[0]
    elif dtype == "Int16":
        return struct.unpack('<h', struct.pack('<H', words[0]))[0]
    else:  # Uint16
        return words[0]

def print_help():
    print("\n--- Available Commands ---")
    print("  <keyword> <value>   Set a variable (e.g., 'flagEnableRunAndIdentify 1' or 'speedRef_Hz 20.5')")
    print("  read <keyword>      Read current value from RAM (e.g., 'read speed_Hz')")
    print("  read all            Read all configured variables")
    print("  reset               Restore all addresses to their initial startup values")
    print("  reset <keyword>     Restore a single variable to its initial value")
    print("  clear               Clear the terminal screen")
    print("  help                Show this help menu and keyword list")
    print("  exit                Safely stop motor and quit\n")
    print("--- Configured Keywords ---")
    for key, (addr, dtype, desc) in MOTOR_VARS.items():
        print(f"  {key:<24} | 0x{addr:08X} | {dtype:<7} | {desc}")
    print()

def read_raw_words(client, key):
    addr, dtype, _ = MOTOR_VARS[key]
    word_count = get_word_count(dtype)
    res = client.execute({
        "name": "readData",
        "page": 0,
        "address": addr,
        "numValues": word_count,
        "typeSize": 16
    })
    return list(res["values"])

def read_var(client, key):
    _, dtype, _ = MOTOR_VARS[key]
    return decode_value(read_raw_words(client, key), dtype)

def write_var(client, key, val_str):
    addr, dtype, _ = MOTOR_VARS[key]
    words = encode_value(val_str, dtype)
    client.execute({
        "name": "writeData",
        "page": 0,
        "address": addr,
        "values": words,
        "typeSize": 16
    })

def capture_snapshot(client):
    snapshot = {}
    for key in MOTOR_VARS:
        snapshot[key] = read_raw_words(client, key)
    return snapshot

def restore_snapshot(client, snapshot, target_key=None):
    keys_to_reset = [target_key] if target_key else list(snapshot.keys())
    if "speedRef_Hz" in keys_to_reset:
        keys_to_reset.remove("speedRef_Hz")
        keys_to_reset.insert(0, "speedRef_Hz")
    if "flagEnableRunAndIdentify" in keys_to_reset:
        keys_to_reset.remove("flagEnableRunAndIdentify")
        keys_to_reset.append("flagEnableRunAndIdentify")

    for key in keys_to_reset:
        addr, dtype, _ = MOTOR_VARS[key]
        raw_words = snapshot[key]
        client.execute({
            "name": "writeData",
            "page": 0,
            "address": addr,
            "values": raw_words,
            "typeSize": 16
        })
        print(f"  Restored {key:<24} -> {decode_value(raw_words, dtype)}")

def main():
    client = DSSClient('localhost', 4444)
    client.open()

    print(client.execute({"name": "configure", "ccxml": CCXML_PATH}))
    print(client.execute({"name": "open", "core": "Texas Instruments XDS110 USB Debug Probe_0/C28xx_CPU1"}))
    print(client.execute({"name": "connect"}))
    print(client.execute({"name": "runAsynch"}))

    print("Connected to F28P65x over JTAG. Capturing initial RAM values...")
    initial_snapshot = capture_snapshot(client)
    print_help()

    try:
        while True:
            raw_input = input("ti-motor> ").strip()
            if not raw_input:
                continue

            parts = raw_input.split()
            cmd = parts[0].lower()

            if cmd in ("exit", "quit"):
                break

            elif cmd == "clear":
                os.system('cls' if os.name == 'nt' else 'clear')

            elif cmd == "help":
                print_help()

            elif cmd == "reset":
                if len(parts) == 1:
                    print("Resetting all variables to initial values...")
                    restore_snapshot(client, initial_snapshot)
                elif parts[1] in MOTOR_VARS:
                    restore_snapshot(client, initial_snapshot, target_key=parts[1])
                else:
                    print(f"Unknown keyword '{parts[1]}'. Type 'help' to see valid keywords.")

            elif cmd == "read":
                if len(parts) < 2:
                    print("Usage: read <keyword> or read all")
                elif parts[1].lower() == "all":
                    for key in MOTOR_VARS:
                        val = read_var(client, key)
                        print(f"  {key:<24} = {val}")
                elif parts[1] in MOTOR_VARS:
                    val = read_var(client, parts[1])
                    print(f"  {parts[1]} = {val}")
                else:
                    print(f"Unknown keyword '{parts[1]}'. Type 'help' to see valid keywords.")

            elif parts[0] in MOTOR_VARS:
                if len(parts) != 2:
                    print(f"Usage: {parts[0]} <value>")
                    continue
                try:
                    write_var(client, parts[0], parts[1])
                    print(f"Set {parts[0]} -> {parts[1]}")
                except ValueError:
                    print(f"Invalid value '{parts[1]}' for type {MOTOR_VARS[parts[0]][1]}")

            else:
                print(f"Unknown command or keyword '{parts[0]}'. Type 'help' for options.")

    finally:
        print("\nRestoring initial values and disconnecting...")
        try:
            restore_snapshot(client, initial_snapshot)
        except Exception:
            pass
        client.close()

if __name__ == "__main__":
    main()