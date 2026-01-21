#!/usr/bin/env python3
"""
test_gazebo_control.py
Direct JSON protocol test to control UAV in Gazebo (simulates ArduPilot commands)
This bypasses ArduPilot to test if Gazebo plugin responds to control inputs.
"""

import socket
import struct
import json
import time
import math

class GazeboControlTest:
    def __init__(self, host='127.0.0.1', port_out=9002):
        """
        Initialize connection to Gazebo ArduPilot plugin
        port_out: Port where Gazebo listens (fdm_port_in in SDF)
        """
        self.host = host
        self.port_out = port_out
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        print(f"[test] Initialized UDP socket to {host}:{port_out}")
        
    def send_servo_packet(self, servos):
        """
        Send servo commands to Gazebo (simulates ArduPilot output)
        servos: list of 16 PWM values (typically 1000-2000, neutral=1500)
        """
        # JSON format expected by ArduPilot Gazebo plugin
        # Based on: https://github.com/ArduPilot/ardupilot_gazebo
        packet = {
            "timestamp": time.time(),
            "servos": servos
        }
        
        json_str = json.dumps(packet)
        json_bytes = json_str.encode('utf-8')
        
        try:
            self.sock.sendto(json_bytes, (self.host, self.port_out))
            return True
        except Exception as e:
            print(f"[test] Error sending packet: {e}")
            return False
    
    def test_neutral(self):
        """Test 1: Send neutral commands (all surfaces centered)"""
        print("\n=== TEST 1: Neutral Position ===")
        print("All control surfaces centered, no throttle")
        servos = [1500] * 16  # All neutral
        servos[2] = 1000      # Throttle to minimum
        
        for i in range(10):
            self.send_servo_packet(servos)
            print(f"[test] Sent neutral packet {i+1}/10")
            time.sleep(0.1)
    
    def test_throttle_sweep(self):
        """Test 2: Sweep throttle from min to max"""
        print("\n=== TEST 2: Throttle Sweep ===")
        print("Gradually increase throttle, should see propeller spin")
        
        for throttle_pwm in range(1000, 2000, 50):
            servos = [1500] * 16
            servos[2] = throttle_pwm  # Channel 2 = Throttle
            
            self.send_servo_packet(servos)
            print(f"[test] Throttle PWM: {throttle_pwm}")
            time.sleep(0.2)
        
        # Return to idle
        servos = [1500] * 16
        servos[2] = 1000
        self.send_servo_packet(servos)
        print("[test] Throttle returned to idle")
    
    def test_aileron(self):
        """Test 3: Test aileron deflection (roll)"""
        print("\n=== TEST 3: Aileron Test (Roll) ===")
        print("Move ailerons left and right")
        
        # Left roll
        print("[test] Rolling LEFT...")
        for _ in range(20):
            servos = [1500] * 16
            servos[0] = 1200  # Channel 0 = Roll (aileron)
            servos[2] = 1000  # Throttle off
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Neutral
        print("[test] Centering...")
        for _ in range(10):
            servos = [1500] * 16
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Right roll
        print("[test] Rolling RIGHT...")
        for _ in range(20):
            servos = [1500] * 16
            servos[0] = 1800  # Channel 0 = Roll
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Return to neutral
        print("[test] Returning to neutral...")
        for _ in range(10):
            servos = [1500] * 16
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
    
    def test_elevator(self):
        """Test 4: Test elevator deflection (pitch)"""
        print("\n=== TEST 4: Elevator Test (Pitch) ===")
        print("Move elevator up and down")
        
        # Pitch up
        print("[test] Pitching UP...")
        for _ in range(20):
            servos = [1500] * 16
            servos[1] = 1800  # Channel 1 = Pitch (elevator)
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Neutral
        print("[test] Centering...")
        for _ in range(10):
            servos = [1500] * 16
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Pitch down
        print("[test] Pitching DOWN...")
        for _ in range(20):
            servos = [1500] * 16
            servos[1] = 1200
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Return to neutral
        print("[test] Returning to neutral...")
        for _ in range(10):
            servos = [1500] * 16
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
    
    def test_rudder(self):
        """Test 5: Test rudder deflection (yaw)"""
        print("\n=== TEST 5: Rudder Test (Yaw) ===")
        print("Move rudder left and right")
        
        # Yaw left
        print("[test] Yawing LEFT...")
        for _ in range(20):
            servos = [1500] * 16
            servos[3] = 1200  # Channel 3 = Yaw (rudder)
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Neutral
        print("[test] Centering...")
        for _ in range(10):
            servos = [1500] * 16
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Yaw right
        print("[test] Yawing RIGHT...")
        for _ in range(20):
            servos = [1500] * 16
            servos[3] = 1800
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Return to neutral
        print("[test] Returning to neutral...")
        for _ in range(10):
            servos = [1500] * 16
            servos[2] = 1000
            self.send_servo_packet(servos)
            time.sleep(0.1)
    
    def test_combined_flight(self):
        """Test 6: Combined maneuver with throttle"""
        print("\n=== TEST 6: Combined Flight Test ===")
        print("Throttle + coordinated turn")
        
        # Throttle up
        print("[test] Throttle up...")
        for throttle in range(1000, 1700, 50):
            servos = [1500] * 16
            servos[2] = throttle
            self.send_servo_packet(servos)
            time.sleep(0.2)
        
        # Coordinated right turn (aileron + rudder)
        print("[test] Right turn with throttle...")
        for i in range(30):
            servos = [1500] * 16
            servos[0] = 1700  # Roll right
            servos[3] = 1700  # Yaw right
            servos[2] = 1600  # Maintain throttle
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Return to straight flight
        print("[test] Straightening out...")
        for i in range(20):
            servos = [1500] * 16
            servos[2] = 1600
            self.send_servo_packet(servos)
            time.sleep(0.1)
        
        # Throttle down
        print("[test] Throttle down...")
        for throttle in range(1600, 1000, -50):
            servos = [1500] * 16
            servos[2] = throttle
            self.send_servo_packet(servos)
            time.sleep(0.2)
        
        print("[test] Test complete!")
    
    def run_all_tests(self):
        """Run complete test suite"""
        print("=" * 60)
        print("GAZEBO ARDUPILOT PLUGIN CONTROL TEST")
        print("=" * 60)
        print("\nMake sure:")
        print("1. Gazebo is running: gz sim worlds/runway_world.sdf")
        print("2. UAV model is spawned: python3 scripts/spawn_model.py")
        print("3. Watch Gazebo GUI to see control surface movements")
        print("\nStarting tests in 3 seconds...")
        time.sleep(3)
        
        try:
            self.test_neutral()
            time.sleep(1)
            
            self.test_throttle_sweep()
            time.sleep(1)
            
            self.test_aileron()
            time.sleep(1)
            
            self.test_elevator()
            time.sleep(1)
            
            self.test_rudder()
            time.sleep(1)
            
            self.test_combined_flight()
            
            print("\n" + "=" * 60)
            print("ALL TESTS COMPLETED")
            print("=" * 60)
            print("\nIf you saw control surface movements in Gazebo:")
            print("  ✓ Plugin is working correctly")
            print("  ✓ Problem is with ArduPilot ↔ Gazebo communication")
            print("\nIf no movement:")
            print("  ✗ Check GZ_SIM_SYSTEM_PLUGIN_PATH environment variable")
            print("  ✗ Check Gazebo console for plugin load errors")
            print("  ✗ Verify model has ArduPilotPlugin configured")
            
        except KeyboardInterrupt:
            print("\n[test] Test interrupted by user")
        except Exception as e:
            print(f"\n[test] Error during tests: {e}")
            import traceback
            traceback.print_exc()
        finally:
            self.sock.close()
            print("\n[test] Socket closed")

def main():
    import sys
    
    # Parse command line arguments
    port = 9002  # Default fdm_port_in from SDF
    
    if len(sys.argv) > 1:
        try:
            port = int(sys.argv[1])
        except ValueError:
            print(f"Usage: {sys.argv[0]} [port]")
            print(f"  port: UDP port where Gazebo listens (default: 9002)")
            sys.exit(1)
    
    tester = GazeboControlTest(port_out=port)
    tester.run_all_tests()

if __name__ == "__main__":
    main()
