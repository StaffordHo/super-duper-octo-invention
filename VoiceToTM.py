import os
import logging
import speech_recognition as sr
from word2number import w2n
import json
import requests
from XOR_CheckSum import xor_checksum_string
import socket
import time
from threading import Thread, Lock

# Configure logging for production-level use
logging.basicConfig(
    filename='voice_recognition.log',
    level=logging.INFO,
    format='%(asctime)s - %(levelname)s - %(message)s'
)

SERVER_HOST = '192.168.1.2'
SERVER_PORT = 502
HOST = '192.168.1.2'    # The remote host
PORT = 5890
history = "none"
current = ""
speed = '50' #in percentage
acceleration = '300' #in ms
distance = '0'

# Homophone map for commands
homophone_map = {
    "up": ["up"],  # No common homophones
    "down": ["down"],  # No common homophones
    "left": ["left"],  # No common homophones
    "right": ["right", "write", "wright", "rite"],
    "grab": ["grab","grant", "gray"],  # No common homophones
    "hold": ["hold", "hill", "hall"],  # Including slight variations
    "forward": ["forward", "forwards"],  # Including slight variations
    "backward": ["backward", "backwards","back"],  # Including slight variations
    "release": ["release", "re-lease", "releas","willis"],  # Including common variations and misspellings
    "goodbye": ["goodbye"]  # No common homophones
}

# Function to build a reverse lookup map from the homophone map
def build_reverse_homophone_map(homophone_map):
    reverse_map = {}
    for key, words in homophone_map.items():
        for word in words:
            reverse_map[word] = key
    return reverse_map

# Function to normalize input command
def normalize_command(command):
    # Build the reverse homophone map for normalization
    reverse_homophone_map = build_reverse_homophone_map(homophone_map)
    return reverse_homophone_map.get(command.lower(), command)

def process_voice_command():
    """
    Captures and processes the user's voice command.
    Returns the recognized command as a string or an error code (-1, -2) for failure cases.
    """
    recognizer = sr.Recognizer()
    try:
        with sr.Microphone() as source:
            print("Listening...")
            recognizer.adjust_for_ambient_noise(source)  # Adjust for background noise
            audio = recognizer.listen(source)
        
        # Recognize the audio and convert it to text
        command = recognizer.recognize_google(audio).lower()
        logging.info(f"Recognized command: {command}")
        print(command)

        if command.startswith("amy"):
            return command.replace("amy", "", 1).strip()
        else:
            print('Please start your command with "bobby" to proceed.')
            logging.warning('Command did not start with "bobby". Ignored.')
            return None  # Command ignored if it doesn't start with "Bobby"

    except sr.UnknownValueError:
        logging.error("Speech recognition could not understand the audio.")
        print("Sorry, I didn't understand that.")
        return -1
    except sr.RequestError:
        logging.error("Could not request results from the speech recognition service.")
        print("Sorry, there was an issue connecting to the service.")
        return -2
    except Exception as e:
        logging.exception(f"Unexpected error during voice command processing: {e}")
        print("An unexpected error occurred. Please try again.")
        return -3  # Indicate an unexpected error
    




#def send_data_to_plc(direction, distance, file_path="plc_command.json", plc_url=None):
    """
    Packages `direction` and `distance` into a JSON file and optionally sends it to a PLC.
    
    Parameters:
    - direction (str): The direction to send (e.g., "up", "down").
    - distance (int): The distance value to send.
    - file_path (str): The path to save the JSON file. Default is "plc_command.json".
    - plc_url (str): The URL of the PLC for sending data. If None, the function will only save the JSON to a file.
    
    Returns:
    - str: Success message or error details.
    """
    try:
        # Create a dictionary for the data
        data = {
            "direction": direction,
            "distance": distance
        }

        # Save the data to a JSON file
        with open(file_path, "w") as json_file:
            json.dump(data, json_file)
        print(f"JSON file saved successfully at {file_path}")

        # If a PLC URL is provided, send the data as a POST request
        if plc_url:
            response = requests.post(plc_url, data=json.dumps(data), headers={"Content-Type": "application/json"})
            
            if response.status_code == 200:
                return "Data sent successfully to PLC."
            else:
                return f"Failed to send data. Status code: {response.status_code}"

        return "JSON file created successfully without sending to PLC."

    except Exception as e:
        return f"An error occurred: {e}"


def parse_direction_and_distance(command):
    """
    Parses the voice command to extract the direction and distance.
    Returns a tuple (direction, distance) or (direction, None) if parsing fails.
    """
    try:
        words = command.split()
        words = [normalize_command(word) for word in words]
        
        # If the command is just a single word for specific cases, handle it directly
        if len(words) == 1 and words[0] in {"hold", "grab","release", "goodbye"}:
            
            return words[0], None
        
        # For other commands, parse as direction and distance
        direction = words[0]
        distance_word = " ".join(words[1:])

        # Convert distance word to number (e.g., "twenty five" -> 25)
        distance_number = w2n.word_to_num(distance_word)
        return direction, distance_number

    except ValueError:
        logging.error(f"Failed to parse distance: {command}")
        return direction, None  # Unable to parse the number
    except Exception as e:
        logging.exception(f"Unexpected error during command parsing: {e}")
        return direction, None

def sendcommand(data):
     
    structured = '1,' + data 
    datasize = len(structured)
    print("Data Size: " + str(datasize))
    checksumstring = 'TMSCT,' + str(datasize) + ',1,' + data + ','
    checksum = hex(xor_checksum_string(checksumstring))[2:]
    if len(checksum) < 2:
        checksum = '0' + checksum

    print("Checksum: " + checksum)

    FStructure = '$TMSCT,' + str(datasize) + ',1,' + data + ',*' + checksum.upper() + "\r\n"
    print("Structure: " + FStructure)
    structure(FStructure)   

def structure(FStructure):
    
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.connect((HOST, PORT))
        s.sendall('$TMSCT,22,1,StopAndClearBuffer(),*67\r\n'.encode())
        s.sendall(FStructure.encode())
        data = s.recv(1024)
        data1 = s.recv(1024)
    print('Received', repr(data)+repr(data1))

def main():
    """
    Main function to handle the voice recognition loop.
    """
    print("Hello, welcome to my voice recognition system.")
    print('I will be helping you with your work. Please start each command with "bobby".')

    while True:
        command = process_voice_command()
        if command is None:
            continue  # Skip to the next iteration if the command was ignored

        if command in (-1, -2, -3):
            continue  # Skip if an error occurred during processing
       
        direction, distance = parse_direction_and_distance(command)
        
        if distance is not None or direction in {"hold", "grab", "release", "goodbye"}:
            
            if direction == "up":
                result = f"Robot move up {distance} units"
                data = 'Move_PTP("TPP",0,0,-' + str(distance) +',0,0,0,'+ speed +',' + acceleration +',0,true)'
                sendcommand(data)
            elif direction == "down":
                result = f"Robot move down {distance} units"
                data = 'Move_PTP("TPP",0,0,' + str(distance) + ',0,0,0,'+ speed +',' + acceleration +',0,true)'
                sendcommand(data)
            elif direction == "left":
                result = f"Robot move left {distance} units"
                data = 'Move_PTP("TPP",' + str(distance) + ',0,0,0,0,0,'+ speed +',' + acceleration +',0,true)'
                
                sendcommand(data)
            elif direction == "right":
                result = f"Robot move right {distance} units"
                data = 'Move_PTP("TPP",-'+ str(distance) + ',0,0,0,0,0,'+ speed +',' + acceleration +',0,true)'
                sendcommand(data)
            elif direction == "forward":
                result = f"Robot move forward {distance} units"
                data = 'Move_PTP("TPP",0,'+ str(distance) +',0,0,0,0,'+ speed +',' + acceleration +',0,true)'
                sendcommand(data)
            elif direction == "backward":
                result = f"Robot move backward {distance} units"
                data = 'Move_PTP("TPP",0,-'+ str(distance) +',0,0,0,0,'+ speed +',' + acceleration +',0,true)'
                sendcommand(data)
            elif direction == "stop":
                result = "Robot stop"
                data = 'StopAndClearBuffer()'
                sendcommand(data)
            elif direction == "grab":
                result = "Robot grabber grab"                    
            elif direction == "hold":
                result = "Robot grabber release"                   
            elif direction == "release":
                result = "Robot grabber release"                    
            elif direction == "goodbye":
                result = "Shutting down speech recognition module"                    
            else :
                result = "Unknown command"
            
        else:
            result = "Invalid or missing distance value"
            logging.warning("Distance parsing failed or missing value provided.")

        print(result)
        logging.info(f"Result: {result}")

        if result == "Shutting down speech recognition module":
            logging.info("System shutting down as per user request.")
            break
        
if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nExiting voice recognition system.")
        logging.info("Program terminated by user with a keyboard interrupt.")
    except Exception as e:
        logging.exception(f"Fatal error in main program: {e}")
