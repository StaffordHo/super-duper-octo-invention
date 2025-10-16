# -*- coding: utf-8 -*-
"""
Created on Mon Sep 22 18:05:44 2025

@author: User
"""

import cv2
import numpy as np
import mediapipe as mp
from pymodbus.client import ModbusSerialClient
import time

# RS485 / Modbus RTU client
client = ModbusSerialClient(
    #method='rtu',
    port='COM5',       # Change this to your port, e.g. '/dev/ttyUSB0'
    baudrate=115200,
    bytesize=8,
    parity='N',
    stopbits=1,
    timeout=0.2
)

# Initialize MediaPipe Hands
mp_hands = mp.solutions.hands
hands = mp_hands.Hands(
    static_image_mode=False,
    max_num_hands=1,
    min_detection_confidence=0.5,
    min_tracking_confidence=0.5
)
mp_drawing = mp.solutions.drawing_utils

# Start webcam
cap = cv2.VideoCapture(0)

while cap.isOpened():
    success, frame = cap.read()
    if not success:
        break

    # Flip and convert color
    frame = cv2.flip(frame, 1)
    rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

    # Process frame
    results = hands.process(rgb_frame)

    # Draw hand landmarks
    if results.multi_hand_landmarks:
        for hand_landmarks in results.multi_hand_landmarks:
            mp_drawing.draw_landmarks(
                frame, hand_landmarks, mp_hands.HAND_CONNECTIONS)
    if results.multi_hand_world_landmarks:
        for hand_landmarks in results.multi_hand_world_landmarks:
            points_cm = [
            (
                round(landmark.x * 100, 2),
                round(landmark.y * 100, 2),
                round(landmark.z * 100, 2)
            )
            for landmark in hand_landmarks.landmark
        ]
        print("Hand landmarks (cm):", points_cm)
    # Display
    cv2.imshow('Hand Pose Estimation', frame)
   # try use finger tips and the orign to control the hand
    if cv2.waitKey(1) & 0xFF == 27:  # ESC to exit
        break

cap.release()
cv2.destroyAllWindows()
