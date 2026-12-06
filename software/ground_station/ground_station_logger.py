#!/usr/bin/env python3
"""
Adaptive UFLS Ground Station Telemetry Logger & Real-Time Console
Author: VISHVA J (RA2411004020107) & THARUN D (RA2411004020112)
Course: 21ECC301P - SRM Institute of Science and Technology
"""
import argparse
import csv
import os
import sys
import time
from datetime import datetime

DEFAULT_SERIAL_PORT = 'COM4'    # Target UART Port
DEFAULT_BAUD_RATE = 115200      # Telemetry Baud Rate
DEFAULT_LOG_DIR = './telemetry_logs'


def parse_args():
    parser = argparse.ArgumentParser(
        description='Adaptive UFLS Supervisory Ground Station Telemetry Logger'
    )
    parser.add_argument('--port', default=DEFAULT_SERIAL_PORT, help='Target UART port (default: COM4)')
    parser.add_argument('--baud', type=int, default=DEFAULT_BAUD_RATE, help='Telemetry baud rate (default: 115200)')
    parser.add_argument('--log-dir', default=DEFAULT_LOG_DIR, help='Directory for CSV logs (default: ./telemetry_logs)')
    return parser.parse_args()


def main():
    args = parse_args()
    import serial
    serial_port = args.port
    baud_rate = args.baud
    log_dir = args.log_dir

    os.makedirs(log_dir, exist_ok=True)
    timestamp_str = datetime.now().strftime('%Y%m%d_%H%M%S')
    log_filename = os.path.join(log_dir, f'ufls_telemetry_{timestamp_str}.csv')

    print('================================================================')
    print('   ADAPTIVE UFLS SUPERVISORY GROUND STATION - SRM ECE           ')
    print(f'   Connecting to Controller on {serial_port} @ {baud_rate} bps... ')
    print('================================================================')

    try:
        ser = serial.Serial(serial_port, baud_rate, timeout=1.0)
        time.sleep(2.0)  # Allow MCU serial stabilization
        ser.reset_input_buffer()
        print(f'[STATUS: CONNECTED] Telemetry stream active -> Logging to: {log_filename}')
    except serial.SerialException as e:
        print(f'[FATAL ERROR] Unable to open serial port {serial_port}: {e}')
        sys.exit(1)

    with open(log_filename, mode='w', newline='') as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            'Timestamp', 'Frequency_Hz', 'ROCOF_Hz_s',
            'Stage1_Load', 'Stage2_Load', 'Stage3_Load',
            'Critical_Load', 'System_State'
        ])

        try:
            while True:
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                if not line or not line.startswith('$UFLS'):
                    continue

                # Packet Format: $UFLS,freq,rocof,s1,s2,s3,crit,state*CHECKSUM
                parts = line.split('*')[0].split(',')
                if len(parts) >= 8:
                    f_val = float(parts[1])
                    rocof = float(parts[2])
                    s1_state = 'ONLINE' if parts[3] == '1' else 'TRIPPED'
                    s2_state = 'ONLINE' if parts[4] == '1' else 'TRIPPED'
                    s3_state = 'ONLINE' if parts[5] == '1' else 'TRIPPED'
                    crit = 'ONLINE' if parts[6] == '1' else 'FAULT'
                    sys_st = parts[7]
                    now_str = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]

                    # Write to persistent CSV log
                    writer.writerow([
                        now_str, f_val, rocof,
                        s1_state, s2_state, s3_state,
                        crit, sys_st
                    ])
                    csv_file.flush()

                    # Console Live Formatted Display
                    alert_flag = ' [ALERT: CONTINGENCY]' if f_val <= 49.50 else ''
                    print(
                        f'[{now_str}] f={f_val:6.2f} Hz | df/dt={rocof:+6.2f} Hz/s | '
                        f'S1:{s1_state[:4]} S2:{s2_state[:4]} S3:{s3_state[:4]} '
                        f'CRIT:{crit[:4]} | State:{sys_st:10}{alert_flag}'
                    )
        except KeyboardInterrupt:
            print('\n[STATUS] User terminated telemetry ground station. Closing files.')
        finally:
            ser.close()
            print('[STATUS] Serial port successfully closed.')


if __name__ == '__main__':
    main()
