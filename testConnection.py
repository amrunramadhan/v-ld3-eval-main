import serial
import time

# Update this to your radar board's active COM port
PORT = "COM6"
BAUD_RATE = 115200

def test_radar_connection():
    print(f"Attempting to connect to radar on {PORT}...")
    
    try:
        # Open the serial port
        with serial.Serial(PORT, BAUD_RATE, timeout=2) as ser:
            time.sleep(1) # Allow port to settle
            
            # Send a basic test command (stops the sensor and prompts a response)
            command = "sensorStop 0\n"
            print(f"Sending test command: {command.strip()}")
            ser.write(command.encode("utf-8"))
            
            # Read the response from the radar board
            time.sleep(0.5)
            response = ser.read_all().decode("utf-8", errors="ignore")
            
            if "Done" in response:
                print("\nSUCCESS: Radar board responded correctly!")
                print(f"Received from board:\n{response.strip()}")
            else:
                print("\nWARNING: Port opened, but unexpected or no response received.")
                print(f"Raw response: {repr(response)}")
                
    except Exception as e:
        print(f"\nERROR: Could not open port {PORT}. Details: {e}")

if __name__ == "__main__":
    test_radar_connection()