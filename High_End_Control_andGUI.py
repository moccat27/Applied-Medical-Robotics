#!/usr/bin/env python3
"""
2-DOF Robotic Arm GUI Controller
Applied Medical Robotics - King's College London
"""

import math
import serial
import time
import threading
import tkinter as tk
from tkinter import ttk, messagebox
from collections import deque

# Configuration
PORT = "COM3"
BAUD = 115200

# Link lengths (mm)
L1 = 80.0
L2 = 80.0

# Motor encoder resolution
TPR_A = 1500.0
TPR_B = 1500.0

# Page dimensions (mm)
PAGE_WIDTH_MM = 80.0
PAGE_HEIGHT_MM = 80.0

# GUI scaling
SCALE = 4


def inverse_kinematics(x_mm, y_mm, elbow_up=False):
    """Calculate joint angles for a target position using geometric IK."""
    x = float(x_mm)
    y = float(y_mm)

    r2 = x * x + y * y
    r = math.sqrt(r2)

    if r > (L1 + L2) or r < abs(L1 - L2):
        raise ValueError(f"Target ({x:.1f}, {y:.1f}) mm is out of reach")

    cos_theta2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    cos_theta2 = max(-1.0, min(1.0, cos_theta2))

    theta2 = math.acos(cos_theta2)
    if elbow_up:
        theta2 = -theta2

    k1 = L1 + L2 * math.cos(theta2)
    k2 = L2 * math.sin(theta2)
    theta1 = math.atan2(y, x) - math.atan2(k2, k1)

    return math.degrees(theta1), math.degrees(theta2)


def inverse_kinematics_both(x_mm, y_mm):
    """Return both elbow-up and elbow-down IK solutions if valid."""
    solutions = []
    for elbow_up in (False, True):
        try:
            th1, th2 = inverse_kinematics(x_mm, y_mm, elbow_up=elbow_up)
            solutions.append((th1, th2))
        except ValueError:
            continue

    if not solutions:
        raise ValueError(f"No IK solution for ({x_mm:.1f}, {y_mm:.1f})")
    return solutions


def forward_kinematics(theta1_deg, theta2_deg):
    """Calculate end-effector position from joint angles."""
    t1 = math.radians(theta1_deg)
    t2 = math.radians(theta2_deg)

    x = L1 * math.cos(t1) + L2 * math.cos(t1 + t2)
    y = L1 * math.sin(t1) + L2 * math.sin(t1 + t2)
    return x, y


def get_joint_positions(theta1_deg, theta2_deg):
    """Get base, elbow, and end-effector positions for visualisation."""
    t1 = math.radians(theta1_deg)
    t2 = math.radians(theta2_deg)
    
    base = (0, 0)
    elbow_x = L1 * math.cos(t1)
    elbow_y = L1 * math.sin(t1)
    elbow = (elbow_x, elbow_y)
    
    ee_x = elbow_x + L2 * math.cos(t1 + t2)
    ee_y = elbow_y + L2 * math.sin(t1 + t2)
    end_effector = (ee_x, ee_y)
    
    return base, elbow, end_effector


class RobotArmGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("2-DOF Robot Arm Controller - Applied Medical Robotics")
        self.root.geometry("1200x800")
        
        self.ser = None
        self.serial_connected = False
        
        # 5-point calibration state
        # Stores measured angles at each calibration point to compute IK correction offsets
        self.calibrated = False
        self.cal_step = 0
        
        # Calibration points store (theta1, theta2) at each location
        self.angles_BL = None  # (0, 0)
        self.angles_BR = None  # (80, 0)
        self.angles_TR = None  # (80, 80)
        self.angles_TL = None  # (0, 80)
        self.angles_CC = None  # (40, 40) - centre point for correction
        
        # Base frame positions at calibration points
        self.corner_BL = None
        self.corner_BR = None
        self.corner_TR = None
        self.corner_TL = None
        self.corner_CC = None
        
        self.origin_theta1 = 0
        self.origin_theta2 = 0
        
        # Current robot state from Arduino
        self.current_theta1 = 0.0
        self.current_theta2 = 0.0
        self.target_theta1 = 0.0
        self.target_theta2 = 0.0
        self.done_a = False
        self.done_b = False
        
        self.target_page_x = None
        self.target_page_y = None
        
        # Page canvas bounds
        self.page_canvas_left = None
        self.page_canvas_top = None
        self.page_canvas_right = None
        self.page_canvas_bottom = None
        
        # Page position in canvas (draggable)
        self.page_offset_x = 450
        self.page_offset_y = 550
        self.page_visual_scale = 1.0
        self.page_rotation = 0
        
        # Visualisation settings
        self.viz_theta2_offset = 0.0
        self.viz_swap_xy = False
        self.viz_absolute_theta2 = True
        
        self.swap_xy_var = None
        self.flip_x_var = None
        self.flip_y_var = None
        self.absolute_theta2_var = None
        
        # Drag state
        self.dragging_page = False
        self.drag_start_x = 0
        self.drag_start_y = 0
        
        self.running = True
        self.serial_thread = None
        self.is_moving = False
        self.log_buffer = deque(maxlen=100)
        
        self.setup_gui()
        
    def setup_gui(self):
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.grid(row=0, column=0, sticky="nsew")
        
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=1)
        main_frame.rowconfigure(0, weight=1)
        
        self.setup_control_panel(main_frame)
        self.setup_canvas(main_frame)
        self.setup_status_panel(main_frame)
        self.setup_log_panel(main_frame)
        
    def setup_control_panel(self, parent):
        control_frame = ttk.LabelFrame(parent, text="Controls", padding="10")
        control_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        
        row = 0
        
        # Connection
        ttk.Label(control_frame, text="Serial Connection", font=('Arial', 10, 'bold')).grid(
            row=row, column=0, columnspan=2, sticky="w", pady=(0, 5))
        row += 1
        
        ttk.Label(control_frame, text="Port:").grid(row=row, column=0, sticky="w")
        self.port_var = tk.StringVar(value=PORT)
        self.port_entry = ttk.Entry(control_frame, textvariable=self.port_var, width=15)
        self.port_entry.grid(row=row, column=1, sticky="w", padx=5)
        row += 1
        
        self.connect_btn = ttk.Button(control_frame, text="Connect", command=self.toggle_connection)
        self.connect_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=5)
        row += 1
        
        self.connection_status = ttk.Label(control_frame, text="● Disconnected", foreground="red")
        self.connection_status.grid(row=row, column=0, columnspan=2, sticky="w")
        row += 1
        
        ttk.Separator(control_frame, orient="horizontal").grid(row=row, column=0, columnspan=2, sticky="ew", pady=10)
        row += 1
        
        # Calibration
        ttk.Label(control_frame, text="Calibration", font=('Arial', 10, 'bold')).grid(
            row=row, column=0, columnspan=2, sticky="w", pady=(0, 5))
        row += 1
        
        ttk.Label(control_frame, text="Jog Controls:").grid(row=row, column=0, columnspan=2, sticky="w")
        row += 1
        
        jog_frame = ttk.Frame(control_frame)
        jog_frame.grid(row=row, column=0, columnspan=2, pady=5)
        
        ttk.Label(jog_frame, text="Motor A:").grid(row=0, column=0, padx=5)
        self.jog_a_minus = ttk.Button(jog_frame, text="◄ A", width=5, command=lambda: self.jog('a'))
        self.jog_a_minus.grid(row=0, column=1, padx=2)
        self.jog_a_plus = ttk.Button(jog_frame, text="A ►", width=5, command=lambda: self.jog('d'))
        self.jog_a_plus.grid(row=0, column=2, padx=2)
        
        ttk.Label(jog_frame, text="Motor B:").grid(row=1, column=0, padx=5, pady=5)
        self.jog_b_minus = ttk.Button(jog_frame, text="◄ B", width=5, command=lambda: self.jog('s'))
        self.jog_b_minus.grid(row=1, column=1, padx=2)
        self.jog_b_plus = ttk.Button(jog_frame, text="B ►", width=5, command=lambda: self.jog('w'))
        self.jog_b_plus.grid(row=1, column=2, padx=2)
        row += 1
        
        self.invert_motor_b = tk.BooleanVar(value=False)
        self.invert_checkbox = ttk.Checkbutton(control_frame, text="Invert Motor B", 
                                                variable=self.invert_motor_b)
        self.invert_checkbox.grid(row=row, column=0, columnspan=2, sticky="w", pady=5)
        row += 1
        
        # 5-point calibration buttons
        ttk.Label(control_frame, text="5-Point Calibration:").grid(row=row, column=0, columnspan=2, sticky="w")
        row += 1
        
        cal_frame = ttk.Frame(control_frame)
        cal_frame.grid(row=row, column=0, columnspan=2, pady=5)
        
        self.set_tl_btn = ttk.Button(cal_frame, text="3. TL(0,80)", 
                                     command=lambda: self.set_corner("TL"), width=12, state="disabled")
        self.set_tl_btn.grid(row=0, column=0, padx=1, pady=1)
        
        self.set_tr_btn = ttk.Button(cal_frame, text="1. TR(80,80)", 
                                     command=lambda: self.set_corner("TR"), width=12, state="disabled")
        self.set_tr_btn.grid(row=0, column=2, padx=1, pady=1)
        
        self.set_cc_btn = ttk.Button(cal_frame, text="5. CC(40,40)", 
                                     command=lambda: self.set_corner("CC"), width=12, state="disabled")
        self.set_cc_btn.grid(row=1, column=1, padx=1, pady=1)
        
        self.set_bl_btn = ttk.Button(cal_frame, text="4. BL(0,0)", 
                                     command=lambda: self.set_corner("BL"), width=12, state="disabled")
        self.set_bl_btn.grid(row=2, column=0, padx=1, pady=1)
        
        self.set_br_btn = ttk.Button(cal_frame, text="2. BR(80,0)", 
                                     command=lambda: self.set_corner("BR"), width=12, state="disabled")
        self.set_br_btn.grid(row=2, column=2, padx=1, pady=1)
        row += 1
        
        self.calibration_status = ttk.Label(control_frame, text="● Not Calibrated (0/5)", foreground="orange")
        self.calibration_status.grid(row=row, column=0, columnspan=2, sticky="w", pady=5)
        row += 1
        
        ttk.Separator(control_frame, orient="horizontal").grid(row=row, column=0, columnspan=2, sticky="ew", pady=10)
        row += 1
        
        # Manual target entry
        ttk.Label(control_frame, text="Manual Target (Page mm)", font=('Arial', 10, 'bold')).grid(
            row=row, column=0, columnspan=2, sticky="w", pady=(0, 5))
        row += 1
        
        coord_frame = ttk.Frame(control_frame)
        coord_frame.grid(row=row, column=0, columnspan=2, sticky="ew")
        
        ttk.Label(coord_frame, text="X:").grid(row=0, column=0)
        self.manual_x_var = tk.StringVar(value="40")
        self.manual_x_entry = ttk.Entry(coord_frame, textvariable=self.manual_x_var, width=8)
        self.manual_x_entry.grid(row=0, column=1, padx=5)
        
        ttk.Label(coord_frame, text="Y:").grid(row=0, column=2)
        self.manual_y_var = tk.StringVar(value="40")
        self.manual_y_entry = ttk.Entry(coord_frame, textvariable=self.manual_y_var, width=8)
        self.manual_y_entry.grid(row=0, column=3, padx=5)
        row += 1
        
        self.move_btn = ttk.Button(control_frame, text="Move to Target", 
                                   command=self.move_to_manual_target, state="disabled")
        self.move_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=5)
        row += 1
        
        ttk.Separator(control_frame, orient="horizontal").grid(row=row, column=0, columnspan=2, sticky="ew", pady=10)
        row += 1
        
        # Direct angle control
        ttk.Label(control_frame, text="Direct Angle Control", font=('Arial', 10, 'bold')).grid(
            row=row, column=0, columnspan=2, sticky="w", pady=(0, 5))
        row += 1
        
        angle_frame = ttk.Frame(control_frame)
        angle_frame.grid(row=row, column=0, columnspan=2, sticky="ew")
        
        ttk.Label(angle_frame, text="θ1:").grid(row=0, column=0)
        self.angle1_var = tk.StringVar(value="45")
        self.angle1_entry = ttk.Entry(angle_frame, textvariable=self.angle1_var, width=8)
        self.angle1_entry.grid(row=0, column=1, padx=5)
        
        ttk.Label(angle_frame, text="θ2:").grid(row=0, column=2)
        self.angle2_var = tk.StringVar(value="45")
        self.angle2_entry = ttk.Entry(angle_frame, textvariable=self.angle2_var, width=8)
        self.angle2_entry.grid(row=0, column=3, padx=5)
        row += 1
        
        self.send_angles_btn = ttk.Button(control_frame, text="Send Angles", 
                                          command=self.send_direct_angles, state="disabled")
        self.send_angles_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=5)
        row += 1
        
        ttk.Separator(control_frame, orient="horizontal").grid(row=row, column=0, columnspan=2, sticky="ew", pady=10)
        row += 1
        
        self.stop_btn = ttk.Button(control_frame, text="STOP", command=self.emergency_stop, 
                                   style="Danger.TButton", state="disabled")
        self.stop_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=5)
        row += 1
        
        # Letter drawing
        ttk.Separator(control_frame, orient="horizontal").grid(row=row, column=0, columnspan=2, sticky="ew", pady=10)
        row += 1
        
        ttk.Label(control_frame, text="Draw Letter", font=('Arial', 10, 'bold')).grid(
            row=row, column=0, columnspan=2, sticky="w", pady=(0, 5))
        row += 1
        
        letter_frame = ttk.Frame(control_frame)
        letter_frame.grid(row=row, column=0, columnspan=2, sticky="ew")
        
        ttk.Label(letter_frame, text="Letter:").grid(row=0, column=0)
        self.letter_var = tk.StringVar(value="A")
        self.letter_combo = ttk.Combobox(letter_frame, textvariable=self.letter_var, width=5,
                                         values=["A", "B", "C", "D", "E", "F", "G", "H", "I", "J", "K", "L", "M",
                                                 "N", "O", "P", "R", "S", "T", "U", "V", "W", "X", "Y", "Z"])
        self.letter_combo.grid(row=0, column=1, padx=5)
        self.letter_combo.set("A")
        row += 1
        
        pos_frame = ttk.Frame(control_frame)
        pos_frame.grid(row=row, column=0, columnspan=2, sticky="ew", pady=5)
        
        ttk.Label(pos_frame, text="Start X:").grid(row=0, column=0)
        self.letter_x_var = tk.StringVar(value="20")
        ttk.Entry(pos_frame, textvariable=self.letter_x_var, width=5).grid(row=0, column=1, padx=2)
        
        ttk.Label(pos_frame, text="Y:").grid(row=0, column=2)
        self.letter_y_var = tk.StringVar(value="20")
        ttk.Entry(pos_frame, textvariable=self.letter_y_var, width=5).grid(row=0, column=3, padx=2)
        
        ttk.Label(pos_frame, text="Size:").grid(row=0, column=4)
        self.letter_size_var = tk.StringVar(value="30")
        ttk.Entry(pos_frame, textvariable=self.letter_size_var, width=5).grid(row=0, column=5, padx=2)
        row += 1
        
        self.draw_letter_btn = ttk.Button(control_frame, text="Draw Letter", 
                                          command=self.draw_letter, state="disabled")
        self.draw_letter_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=5)
        
    def setup_canvas(self, parent):
        canvas_frame = ttk.LabelFrame(parent, text="Workspace Visualisation", padding="10")
        canvas_frame.grid(row=0, column=1, sticky="nsew", padx=10)
        
        max_reach = L1 + L2
        canvas_width = int((max_reach + 40) * SCALE)
        canvas_height = int((max_reach + 40) * SCALE)
        
        self.canvas = tk.Canvas(canvas_frame, width=canvas_width, height=canvas_height, 
                                bg='white', highlightthickness=1, highlightbackground='gray')
        self.canvas.pack(expand=True, fill='both')
        
        margin = 60
        self.canvas_center_x = canvas_width // 2
        self.canvas_center_y = canvas_height - margin
        
        self.canvas.bind('<Button-1>', self.on_canvas_click)
        self.canvas.bind('<B1-Motion>', self.on_canvas_drag)
        self.canvas.bind('<ButtonRelease-1>', self.on_canvas_release)
        self.canvas.bind('<Motion>', self.on_canvas_motion)
        
        self.canvas_info = ttk.Label(canvas_frame, text="Complete 5-point calibration, then click page to move")
        self.canvas_info.pack(pady=5)
        
        # Page size control
        size_frame = ttk.Frame(canvas_frame)
        size_frame.pack(pady=5)
        ttk.Label(size_frame, text="Page Size:").pack(side="left", padx=5)
        self.page_scale_var = tk.DoubleVar(value=1.0)
        self.page_scale_slider = ttk.Scale(size_frame, from_=0.5, to=2.0, orient="horizontal", 
                                           length=150, variable=self.page_scale_var,
                                           command=self.on_page_scale_change)
        self.page_scale_slider.pack(side="left", padx=5)
        self.page_scale_label = ttk.Label(size_frame, text="100%")
        self.page_scale_label.pack(side="left", padx=5)
        
        # Theta2 visualisation offset
        viz_frame = ttk.Frame(canvas_frame)
        viz_frame.pack(pady=5)
        ttk.Label(viz_frame, text="Arm θ2 Offset:").pack(side="left", padx=5)
        self.viz_theta2_var = tk.DoubleVar(value=0.0)
        self.viz_theta2_slider = ttk.Scale(viz_frame, from_=-180, to=180, orient="horizontal", 
                                           length=150, variable=self.viz_theta2_var,
                                           command=self.on_viz_theta2_change)
        self.viz_theta2_slider.pack(side="left", padx=5)
        self.viz_theta2_label = ttk.Label(viz_frame, text="0°")
        self.viz_theta2_label.pack(side="left", padx=5)
        
        # Page rotation
        rot_frame = ttk.Frame(canvas_frame)
        rot_frame.pack(pady=5)
        ttk.Label(rot_frame, text="Page Rotation:").pack(side="left", padx=5)
        self.rot_0_btn = ttk.Button(rot_frame, text="0°", width=4, command=lambda: self.set_page_rotation(0))
        self.rot_0_btn.pack(side="left", padx=2)
        self.rot_90_btn = ttk.Button(rot_frame, text="90°", width=4, command=lambda: self.set_page_rotation(90))
        self.rot_90_btn.pack(side="left", padx=2)
        self.rot_180_btn = ttk.Button(rot_frame, text="180°", width=4, command=lambda: self.set_page_rotation(180))
        self.rot_180_btn.pack(side="left", padx=2)
        self.rot_270_btn = ttk.Button(rot_frame, text="270°", width=4, command=lambda: self.set_page_rotation(270))
        self.rot_270_btn.pack(side="left", padx=2)
        self.rot_label = ttk.Label(rot_frame, text="Current: 0°")
        self.rot_label.pack(side="left", padx=5)
        
        # Arm visualisation options
        arm_viz_frame = ttk.Frame(canvas_frame)
        arm_viz_frame.pack(pady=5)
        
        self.absolute_theta2_var = tk.BooleanVar(value=True)
        self.absolute_theta2_checkbox = ttk.Checkbutton(arm_viz_frame, text="θ2 Absolute", 
                                                         variable=self.absolute_theta2_var, command=self.on_swap_xy_change)
        self.absolute_theta2_checkbox.pack(side="left", padx=5)
        
        self.swap_xy_var = tk.BooleanVar(value=False)
        self.swap_xy_checkbox = ttk.Checkbutton(arm_viz_frame, text="Swap X/Y", 
                                                 variable=self.swap_xy_var, command=self.on_swap_xy_change)
        self.swap_xy_checkbox.pack(side="left", padx=5)
        
        self.flip_x_var = tk.BooleanVar(value=False)
        self.flip_x_checkbox = ttk.Checkbutton(arm_viz_frame, text="Flip X", 
                                                variable=self.flip_x_var, command=self.on_swap_xy_change)
        self.flip_x_checkbox.pack(side="left", padx=5)
        
        self.flip_y_var = tk.BooleanVar(value=False)
        self.flip_y_checkbox = ttk.Checkbutton(arm_viz_frame, text="Flip Y", 
                                                variable=self.flip_y_var, command=self.on_swap_xy_change)
        self.flip_y_checkbox.pack(side="left", padx=5)
        
        self.mouse_pos_label = ttk.Label(canvas_frame, text="Mouse: --, --")
        self.mouse_pos_label.pack()
        
        self.draw_workspace()
        
    def setup_status_panel(self, parent):
        status_frame = ttk.LabelFrame(parent, text="Robot Status", padding="10")
        status_frame.grid(row=0, column=2, sticky="nsew", padx=(10, 0))
        
        ttk.Label(status_frame, text="Current Angles:", font=('Arial', 10, 'bold')).grid(
            row=0, column=0, columnspan=2, sticky="w")
        
        ttk.Label(status_frame, text="θ1 (Motor A):").grid(row=1, column=0, sticky="w")
        self.current_theta1_label = ttk.Label(status_frame, text="0.00°", font=('Courier', 10))
        self.current_theta1_label.grid(row=1, column=1, sticky="e", padx=10)
        
        ttk.Label(status_frame, text="θ2 (Motor B):").grid(row=2, column=0, sticky="w")
        self.current_theta2_label = ttk.Label(status_frame, text="0.00°", font=('Courier', 10))
        self.current_theta2_label.grid(row=2, column=1, sticky="e", padx=10)
        
        ttk.Separator(status_frame, orient="horizontal").grid(row=3, column=0, columnspan=2, sticky="ew", pady=10)
        
        ttk.Label(status_frame, text="Target Angles:", font=('Arial', 10, 'bold')).grid(
            row=4, column=0, columnspan=2, sticky="w")
        
        ttk.Label(status_frame, text="θ1 Target:").grid(row=5, column=0, sticky="w")
        self.target_theta1_label = ttk.Label(status_frame, text="0.00°", font=('Courier', 10))
        self.target_theta1_label.grid(row=5, column=1, sticky="e", padx=10)
        
        ttk.Label(status_frame, text="θ2 Target:").grid(row=6, column=0, sticky="w")
        self.target_theta2_label = ttk.Label(status_frame, text="0.00°", font=('Courier', 10))
        self.target_theta2_label.grid(row=6, column=1, sticky="e", padx=10)
        
        ttk.Separator(status_frame, orient="horizontal").grid(row=7, column=0, columnspan=2, sticky="ew", pady=10)
        
        ttk.Label(status_frame, text="End-Effector Position:", font=('Arial', 10, 'bold')).grid(
            row=8, column=0, columnspan=2, sticky="w")
        
        ttk.Label(status_frame, text="X:").grid(row=9, column=0, sticky="w")
        self.ee_x_label = ttk.Label(status_frame, text="0.00 mm", font=('Courier', 10))
        self.ee_x_label.grid(row=9, column=1, sticky="e", padx=10)
        
        ttk.Label(status_frame, text="Y:").grid(row=10, column=0, sticky="w")
        self.ee_y_label = ttk.Label(status_frame, text="0.00 mm", font=('Courier', 10))
        self.ee_y_label.grid(row=10, column=1, sticky="e", padx=10)
        
        ttk.Separator(status_frame, orient="horizontal").grid(row=11, column=0, columnspan=2, sticky="ew", pady=10)
        
        ttk.Label(status_frame, text="Target Position:", font=('Arial', 10, 'bold')).grid(
            row=12, column=0, columnspan=2, sticky="w")
        
        ttk.Label(status_frame, text="X:").grid(row=13, column=0, sticky="w")
        self.target_x_label = ttk.Label(status_frame, text="0.00 mm", font=('Courier', 10))
        self.target_x_label.grid(row=13, column=1, sticky="e", padx=10)
        
        ttk.Label(status_frame, text="Y:").grid(row=14, column=0, sticky="w")
        self.target_y_label = ttk.Label(status_frame, text="0.00 mm", font=('Courier', 10))
        self.target_y_label.grid(row=14, column=1, sticky="e", padx=10)
        
        ttk.Separator(status_frame, orient="horizontal").grid(row=15, column=0, columnspan=2, sticky="ew", pady=10)
        
        ttk.Label(status_frame, text="Position Error:", font=('Arial', 10, 'bold')).grid(
            row=16, column=0, columnspan=2, sticky="w")
        
        ttk.Label(status_frame, text="Distance:").grid(row=17, column=0, sticky="w")
        self.error_label = ttk.Label(status_frame, text="0.00 mm", font=('Courier', 10))
        self.error_label.grid(row=17, column=1, sticky="e", padx=10)
        
        ttk.Separator(status_frame, orient="horizontal").grid(row=18, column=0, columnspan=2, sticky="ew", pady=10)
        
        ttk.Label(status_frame, text="Page Position:", font=('Arial', 10, 'bold')).grid(
            row=19, column=0, columnspan=2, sticky="w")
        
        ttk.Label(status_frame, text="Page X:").grid(row=20, column=0, sticky="w")
        self.page_x_label = ttk.Label(status_frame, text="-- mm", font=('Courier', 10))
        self.page_x_label.grid(row=20, column=1, sticky="e", padx=10)
        
        ttk.Label(status_frame, text="Page Y:").grid(row=21, column=0, sticky="w")
        self.page_y_label = ttk.Label(status_frame, text="-- mm", font=('Courier', 10))
        self.page_y_label.grid(row=21, column=1, sticky="e", padx=10)
        
        ttk.Separator(status_frame, orient="horizontal").grid(row=22, column=0, columnspan=2, sticky="ew", pady=10)
        
        ttk.Label(status_frame, text="Motion Status:", font=('Arial', 10, 'bold')).grid(
            row=23, column=0, columnspan=2, sticky="w")
        
        ttk.Label(status_frame, text="Motor A:").grid(row=24, column=0, sticky="w")
        self.motor_a_status = ttk.Label(status_frame, text="Idle", font=('Courier', 10))
        self.motor_a_status.grid(row=24, column=1, sticky="e", padx=10)
        
        ttk.Label(status_frame, text="Motor B:").grid(row=25, column=0, sticky="w")
        self.motor_b_status = ttk.Label(status_frame, text="Idle", font=('Courier', 10))
        self.motor_b_status.grid(row=25, column=1, sticky="e", padx=10)
        
    def setup_log_panel(self, parent):
        log_frame = ttk.LabelFrame(parent, text="Communication Log", padding="5")
        log_frame.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(10, 0))
        
        self.log_text = tk.Text(log_frame, height=6, wrap="word", font=('Courier', 9))
        self.log_text.pack(side="left", fill="both", expand=True)
        
        scrollbar = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        scrollbar.pack(side="right", fill="y")
        self.log_text.configure(yscrollcommand=scrollbar.set)
        
    def log(self, message):
        timestamp = time.strftime("%H:%M:%S")
        log_line = f"[{timestamp}] {message}\n"
        self.log_text.insert("end", log_line)
        self.log_text.see("end")
    
    def on_page_scale_change(self, value):
        self.page_visual_scale = float(value)
        self.page_scale_label.configure(text=f"{int(self.page_visual_scale * 100)}%")
        self.draw_workspace()
    
    def on_viz_theta2_change(self, value):
        self.viz_theta2_offset = float(value)
        self.viz_theta2_label.configure(text=f"{int(self.viz_theta2_offset)}°")
        self.draw_workspace()
    
    def set_page_rotation(self, degrees):
        self.page_rotation = degrees
        self.rot_label.configure(text=f"Current: {degrees}°")
        self.draw_workspace()
    
    def on_swap_xy_change(self):
        self.draw_workspace()
        
    def toggle_connection(self):
        if self.serial_connected:
            self.disconnect()
        else:
            self.connect()
            
    def connect(self):
        port = self.port_var.get()
        try:
            self.log(f"Connecting to {port}...")
            self.ser = serial.Serial(port, baudrate=BAUD, timeout=0.1)
            time.sleep(2.0)
            
            start = time.time()
            while time.time() - start < 1.0:
                line = self.ser.readline().decode("ascii", errors="ignore").strip()
                if line:
                    self.log(f"[BOOT] {line}")
                    
            self.serial_connected = True
            self.connect_btn.configure(text="Disconnect")
            self.connection_status.configure(text="● Connected", foreground="green")
            
            self.set_tr_btn.configure(state="normal")
            self.send_angles_btn.configure(state="normal")
            self.stop_btn.configure(state="normal")
            
            self.running = True
            self.serial_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
            self.serial_thread.start()
            
            self.log("Connected successfully!")
            
        except Exception as e:
            self.log(f"Connection failed: {e}")
            messagebox.showerror("Connection Error", f"Failed to connect: {e}")
            
    def disconnect(self):
        self.running = False
        if self.serial_thread:
            self.serial_thread.join(timeout=1.0)
        if self.ser:
            self.ser.close()
        self.ser = None
        self.serial_connected = False
        
        self.connect_btn.configure(text="Connect")
        self.connection_status.configure(text="● Disconnected", foreground="red")
        
        self.set_bl_btn.configure(state="disabled")
        self.set_br_btn.configure(state="disabled")
        self.set_tr_btn.configure(state="disabled")
        self.set_tl_btn.configure(state="disabled")
        self.set_cc_btn.configure(state="disabled")
        self.move_btn.configure(state="disabled")
        self.draw_letter_btn.configure(state="disabled")
        self.send_angles_btn.configure(state="disabled")
        self.stop_btn.configure(state="disabled")
        
        self.log("Disconnected.")
        
    def serial_read_loop(self):
        while self.running and self.ser:
            try:
                line = self.ser.readline().decode("ascii", errors="ignore").strip()
                if not line:
                    continue
                    
                if line.startswith("S,"):
                    parts = line.split(",")
                    if len(parts) >= 9:
                        try:
                            _, tA, dA, targA, tB, dB, targB, doneA, doneB = parts[:9]
                            self.current_theta1 = float(dA)
                            self.current_theta2 = float(dB)
                            self.target_theta1 = float(targA)
                            self.target_theta2 = float(targB)
                            
                            if self.invert_motor_b.get():
                                self.current_theta2 = -self.current_theta2
                                self.target_theta2 = -self.target_theta2
                            
                            self.done_a = (doneA == "1")
                            self.done_b = (doneB == "1")
                            
                            self.root.after(0, self.update_status_display)
                        except ValueError:
                            pass
                            
                elif line.startswith("D,"):
                    self.is_moving = False
                    self.root.after(0, lambda: self.log(f"[DONE] {line}"))
                    
                elif line.startswith("RX CMD") or line.startswith("CMD") or line.startswith("JOG"):
                    self.root.after(0, lambda l=line: self.log(f"[Arduino] {l}"))
                    
            except Exception as e:
                if self.running:
                    self.root.after(0, lambda: self.log(f"Serial error: {e}"))
                break
                
    def send_command(self, cmd):
        if self.ser and self.serial_connected:
            self.ser.write((cmd + "\n").encode("ascii"))
            self.log(f">> {cmd}")
            
    def jog(self, direction):
        if self.serial_connected:
            self.send_command(direction)
            
    def set_corner(self, corner):
        """Record calibration point - stores measured angles for IK correction calculation."""
        th1 = self.current_theta1
        th2 = self.current_theta2
        x, y = forward_kinematics(th1, th2)
        
        corner_names = {
            "TR": "Top-Right (80,80)",
            "BR": "Bottom-Right (80,0)",
            "TL": "Top-Left (0,80)",
            "BL": "Bottom-Left (0,0)",
            "CC": "Centre (40,40)"
        }
        
        if corner == "TR":
            self.angles_TR = (th1, th2)
            self.corner_TR = (x, y)
            self.cal_step = 1
            self.set_tr_btn.configure(state="disabled")
            self.set_br_btn.configure(state="normal")
            next_point = "Bottom-Right (80,0)"
        elif corner == "BR":
            self.angles_BR = (th1, th2)
            self.corner_BR = (x, y)
            self.cal_step = 2
            self.set_br_btn.configure(state="disabled")
            self.set_tl_btn.configure(state="normal")
            next_point = "Top-Left (0,80)"
        elif corner == "TL":
            self.angles_TL = (th1, th2)
            self.corner_TL = (x, y)
            self.cal_step = 3
            self.set_tl_btn.configure(state="disabled")
            self.set_bl_btn.configure(state="normal")
            next_point = "Bottom-Left (0,0)"
        elif corner == "BL":
            self.angles_BL = (th1, th2)
            self.corner_BL = (x, y)
            self.origin_theta1 = th1
            self.origin_theta2 = th2
            self.cal_step = 4
            self.set_bl_btn.configure(state="disabled")
            self.set_cc_btn.configure(state="normal")
            next_point = "Centre (40,40)"
        elif corner == "CC":
            self.angles_CC = (th1, th2)
            self.corner_CC = (x, y)
            self.cal_step = 5
            self.set_cc_btn.configure(state="disabled")
            self.calibrated = True
            self.move_btn.configure(state="normal")
            self.draw_letter_btn.configure(state="normal")
            next_point = None
        
        self.log(f"{corner_names[corner]} set: θ1={th1:.2f}°, θ2={th2:.2f}°")
        
        if self.calibrated:
            self.calibration_status.configure(text="● Calibrated ✓ (5/5)", foreground="green")
            self.log("5-point calibration complete!")
        else:
            self.calibration_status.configure(text=f"● Calibrating ({self.cal_step}/5)", foreground="orange")
            self.log(f"Now jog to {next_point} and click the button")
        
        self.draw_workspace()
        
    def calculate_ik_correction(self, x_page, y_page):
        """
        Calculate correction offsets for inverse kinematics based on 5-point calibration.
        
        The calibration points provide measured angles at known page positions. By comparing
        these to theoretical IK solutions, we can compute correction offsets that compensate
        for mechanical inaccuracies, mounting errors, and link length variations.
        
        The centre point provides additional correction for non-linear errors that the
        four corners alone cannot capture.
        """
        if not self.calibrated:
            return 0.0, 0.0
        
        # Normalise page coordinates to 0-1 range
        u = x_page / PAGE_WIDTH_MM
        v = y_page / PAGE_HEIGHT_MM
        
        # Compute theoretical IK solutions at each calibration point
        ik_BL = inverse_kinematics(*self.corner_BL)
        ik_BR = inverse_kinematics(*self.corner_BR)
        ik_TR = inverse_kinematics(*self.corner_TR)
        ik_TL = inverse_kinematics(*self.corner_TL)
        ik_CC = inverse_kinematics(*self.corner_CC)
        
        # Calculate offset at each corner (measured - theoretical)
        offset_BL = (self.angles_BL[0] - ik_BL[0], self.angles_BL[1] - ik_BL[1])
        offset_BR = (self.angles_BR[0] - ik_BR[0], self.angles_BR[1] - ik_BR[1])
        offset_TR = (self.angles_TR[0] - ik_TR[0], self.angles_TR[1] - ik_TR[1])
        offset_TL = (self.angles_TL[0] - ik_TL[0], self.angles_TL[1] - ik_TL[1])
        offset_CC = (self.angles_CC[0] - ik_CC[0], self.angles_CC[1] - ik_CC[1])
        
        # Interpolate corner offsets based on position
        corner_offset_th1 = ((1-u) * (1-v) * offset_BL[0] +
                             u * (1-v) * offset_BR[0] +
                             u * v * offset_TR[0] +
                             (1-u) * v * offset_TL[0])
        
        corner_offset_th2 = ((1-u) * (1-v) * offset_BL[1] +
                             u * (1-v) * offset_BR[1] +
                             u * v * offset_TR[1] +
                             (1-u) * v * offset_TL[1])
        
        # Calculate expected centre offset from corners
        expected_cc_th1 = 0.25 * (offset_BL[0] + offset_BR[0] + offset_TR[0] + offset_TL[0])
        expected_cc_th2 = 0.25 * (offset_BL[1] + offset_BR[1] + offset_TR[1] + offset_TL[1])
        
        # Centre correction term (actual centre offset minus interpolated)
        cc_error_th1 = offset_CC[0] - expected_cc_th1
        cc_error_th2 = offset_CC[1] - expected_cc_th2
        
        # Weight centre correction based on distance from centre
        dist_u = abs(2 * u - 1)
        dist_v = abs(2 * v - 1)
        centre_weight = (1 - dist_u) * (1 - dist_v)
        
        # Final correction combines corner interpolation with centre correction
        correction_th1 = corner_offset_th1 + centre_weight * cc_error_th1
        correction_th2 = corner_offset_th2 + centre_weight * cc_error_th2
        
        return correction_th1, correction_th2
    
    def page_to_base(self, x_page, y_page):
        """Convert page coordinates to base frame coordinates using calibration data."""
        if not self.calibrated:
            raise ValueError("Not calibrated")
        
        u = x_page / PAGE_WIDTH_MM
        v = y_page / PAGE_HEIGHT_MM
        
        x_base = ((1-u) * (1-v) * self.corner_BL[0] +
                  u * (1-v) * self.corner_BR[0] +
                  u * v * self.corner_TR[0] +
                  (1-u) * v * self.corner_TL[0])
        
        y_base = ((1-u) * (1-v) * self.corner_BL[1] +
                  u * (1-v) * self.corner_BR[1] +
                  u * v * self.corner_TR[1] +
                  (1-u) * v * self.corner_TL[1])
        
        return x_base, y_base
        
    def base_to_page(self, x_base, y_base):
        """Convert base frame coordinates back to page coordinates (approximate)."""
        if not self.calibrated:
            return None, None
        
        bl_x, bl_y = self.corner_BL
        tr_x, tr_y = self.corner_TR
        
        if abs(tr_x - bl_x) < 1e-9 or abs(tr_y - bl_y) < 1e-9:
            return None, None
        
        u = (x_base - bl_x) / (tr_x - bl_x) if abs(tr_x - bl_x) > 1e-9 else 0.5
        v = (y_base - bl_y) / (tr_y - bl_y) if abs(tr_y - bl_y) > 1e-9 else 0.5
        
        x_page = u * PAGE_WIDTH_MM
        y_page = v * PAGE_HEIGHT_MM
        
        return x_page, y_page
        
    def move_to_manual_target(self):
        try:
            x_page = float(self.manual_x_var.get())
            y_page = float(self.manual_y_var.get())
            self.move_to_page_coords(x_page, y_page)
        except ValueError:
            messagebox.showerror("Error", "Invalid coordinates")
            
    def move_to_page_coords(self, x_page, y_page):
        """Move to page coordinates using inverse kinematics with calibration correction."""
        if not self.calibrated:
            messagebox.showwarning("Warning", "Please calibrate first!")
            return
            
        if not (0 <= x_page <= PAGE_WIDTH_MM and 0 <= y_page <= PAGE_HEIGHT_MM):
            messagebox.showwarning("Warning", 
                f"Coordinates should be within [0, {PAGE_WIDTH_MM}] x [0, {PAGE_HEIGHT_MM}]")
            return
            
        try:
            self.target_page_x = x_page
            self.target_page_y = y_page
            
            # Convert page coords to base frame
            x_base, y_base = self.page_to_base(x_page, y_page)
            
            # Calculate IK solution
            solutions = inverse_kinematics_both(x_base, y_base)
            
            # Pick solution closest to current position
            ik_th1, ik_th2 = min(
                solutions,
                key=lambda th: (th[0] - self.current_theta1)**2 + (th[1] - self.current_theta2)**2
            )
            
            # Apply calibration-based correction
            corr_th1, corr_th2 = self.calculate_ik_correction(x_page, y_page)
            target_th1 = ik_th1 + corr_th1
            target_th2 = ik_th2 + corr_th2
            
            self.log(f"Moving to page ({x_page:.1f}, {y_page:.1f}) mm")
            self.log(f"  Base coords: ({x_base:.1f}, {y_base:.1f}) mm")
            self.log(f"  IK solution: θ1={ik_th1:.2f}°, θ2={ik_th2:.2f}°")
            self.log(f"  Correction: Δθ1={corr_th1:.2f}°, Δθ2={corr_th2:.2f}°")
            self.log(f"  Final angles: θ1={target_th1:.2f}°, θ2={target_th2:.2f}°")
            
            # Apply motor inversion if needed
            send_th2 = -target_th2 if self.invert_motor_b.get() else target_th2
            
            self.is_moving = True
            self.send_command(f"T {target_th1:.3f} {send_th2:.3f}")
            
            self.draw_workspace()
            
        except ValueError as e:
            messagebox.showerror("Error", str(e))
            
    def send_direct_angles(self):
        try:
            th1 = float(self.angle1_var.get())
            th2 = float(self.angle2_var.get())
            
            send_th2 = -th2 if self.invert_motor_b.get() else th2
            
            self.is_moving = True
            self.send_command(f"T {th1:.3f} {send_th2:.3f}")
        except ValueError:
            messagebox.showerror("Error", "Invalid angles")
            
    def emergency_stop(self):
        th1 = self.current_theta1
        th2 = self.current_theta2
        
        send_th2 = -th2 if self.invert_motor_b.get() else th2
        
        self.send_command(f"T {th1:.3f} {send_th2:.3f}")
        self.is_moving = False
        self.log("EMERGENCY STOP")
    
    def get_single_stroke_letters(self):
        """Letter paths as normalised coordinates (0-1 range)."""
        return {
            "A": [(0, 0), (0.5, 1), (1, 0), (0.75, 0.4), (0.25, 0.4)],
            "B": [(0, 1), (0, 0), (0.7, 0), (1, 0.15), (0.7, 0.4), (0, 0.4), (0.7, 0.4), (1, 0.55), (1, 0.85), (0.7, 1), (0, 1)],
            "C": [(1, 0.85), (0.7, 1), (0.3, 1), (0, 0.7), (0, 0.3), (0.3, 0), (0.7, 0), (1, 0.15)],
            "D": [(0, 1), (0, 0), (0.5, 0), (1, 0.3), (1, 0.7), (0.5, 1), (0, 1)],
            "E": [(1, 1), (0, 1), (0, 0.5), (0.7, 0.5), (0, 0.5), (0, 0), (1, 0)],
            "F": [(0, 0), (0, 1), (1, 1), (0, 1), (0, 0.5), (0.7, 0.5)],
            "G": [(0.8, 0.85), (0.5, 1), (0.2, 0.85), (0, 0.5), (0.2, 0.15), (0.5, 0), (0.8, 0.15), (1, 0.4), (0.5, 0.4)],
            "H": [(0, 1), (0, 0), (0, 0.5), (1, 0.5), (1, 0), (1, 1)],
            "I": [(0.3, 1), (0.7, 1), (0.5, 1), (0.5, 0), (0.3, 0), (0.7, 0)],
            "J": [(0.2, 1), (0.8, 1), (0.5, 1), (0.5, 0.2), (0.3, 0), (0.1, 0.2)],
            "K": [(0, 1), (0, 0), (0, 0.5), (1, 1), (0, 0.5), (1, 0)],
            "L": [(0, 1), (0, 0), (1, 0)],
            "M": [(0, 0), (0, 1), (0.5, 0.4), (1, 1), (1, 0)],
            "N": [(0, 0), (0, 1), (1, 0), (1, 1)],
            "O": [(0.5, 1), (0.85, 0.85), (1, 0.5), (0.85, 0.15), (0.5, 0), (0.15, 0.15), (0, 0.5), (0.15, 0.85), (0.5, 1)],
            "P": [(0, 0), (0, 1), (0.7, 1), (1, 0.85), (1, 0.65), (0.7, 0.5), (0, 0.5)],
            "R": [(0, 0), (0, 1), (0.7, 1), (1, 0.85), (1, 0.65), (0.7, 0.5), (0, 0.5), (1, 0)],
            "S": [(1, 0.85), (0.7, 1), (0.3, 1), (0, 0.8), (0.2, 0.6), (0.8, 0.4), (1, 0.2), (0.7, 0), (0.3, 0), (0, 0.15)],
            "T": [(0, 1), (1, 1), (0.5, 1), (0.5, 0)],
            "U": [(0, 1), (0, 0.2), (0.2, 0), (0.8, 0), (1, 0.2), (1, 1)],
            "V": [(0, 1), (0.5, 0), (1, 1)],
            "W": [(0, 1), (0.25, 0), (0.5, 0.6), (0.75, 0), (1, 1)],
            "X": [(0, 1), (1, 0), (0.5, 0.5), (0, 0), (1, 1)],
            "Y": [(0, 1), (0.5, 0.5), (1, 1), (0.5, 0.5), (0.5, 0)],
            "Z": [(0, 1), (1, 1), (0, 0), (1, 0)],
        }
    
    def draw_letter(self):
        if not self.calibrated:
            messagebox.showwarning("Not Calibrated", "Please calibrate first.")
            return
        
        if not self.serial_connected:
            messagebox.showwarning("Not Connected", "Please connect to Arduino first.")
            return
        
        try:
            letter = self.letter_var.get().upper()
            start_x = float(self.letter_x_var.get())
            start_y = float(self.letter_y_var.get())
            size = float(self.letter_size_var.get())
        except ValueError:
            messagebox.showerror("Error", "Invalid position or size values.")
            return
        
        letters = self.get_single_stroke_letters()
        
        if letter not in letters:
            messagebox.showerror("Error", f"Letter '{letter}' not defined.")
            return
        
        path = letters[letter]
        
        max_x = start_x + size
        max_y = start_y + size
        if max_x > PAGE_WIDTH_MM or max_y > PAGE_HEIGHT_MM or start_x < 0 or start_y < 0:
            messagebox.showwarning("Warning", f"Letter may exceed page bounds!")
        
        self.log(f"Drawing letter '{letter}' at ({start_x}, {start_y}) size {size}mm")
        
        def draw_sequence():
            for i, (px, py) in enumerate(path):
                page_x = start_x + px * size
                page_y = start_y + py * size
                
                self.log(f"  Point {i+1}/{len(path)}: ({page_x:.1f}, {page_y:.1f})")
                self.root.after(0, lambda x=page_x, y=page_y: self.move_to_page_coords(x, y))
                
                time.sleep(0.5)
                while not (self.done_a and self.done_b):
                    time.sleep(0.1)
                time.sleep(0.2)
            
            self.log(f"Letter '{letter}' complete!")
        
        draw_thread = threading.Thread(target=draw_sequence, daemon=True)
        draw_thread.start()
        
    def mm_to_canvas(self, x_mm, y_mm):
        cx = self.canvas_center_x + x_mm * SCALE
        cy = self.canvas_center_y - y_mm * SCALE
        return cx, cy
    
    def mm_to_canvas_arm(self, x_mm, y_mm):
        if self.swap_xy_var is not None and self.swap_xy_var.get():
            x_mm, y_mm = y_mm, x_mm
        
        if self.flip_x_var is not None and self.flip_x_var.get():
            x_mm = -x_mm
        if self.flip_y_var is not None and self.flip_y_var.get():
            y_mm = -y_mm
        
        cx = self.canvas_center_x + x_mm * SCALE
        cy = self.canvas_center_y - y_mm * SCALE
        return cx, cy
        
    def canvas_to_mm(self, cx, cy):
        x_mm = (cx - self.canvas_center_x) / SCALE
        y_mm = (self.canvas_center_y - cy) / SCALE
        return x_mm, y_mm
        
    def draw_workspace(self):
        self.canvas.delete("all")
        
        self.canvas.create_text(400, 15, text="Robot Arm Workspace", font=('Arial', 12, 'bold'), fill='gray')
        
        # Coordinate axes
        axis_len = 40 * SCALE
        bx, by = self.mm_to_canvas_arm(0, 0)
        
        x_axis_end = self.mm_to_canvas_arm(40, 0)
        y_axis_end = self.mm_to_canvas_arm(0, 40)
        
        self.canvas.create_line(bx, by, x_axis_end[0], x_axis_end[1], fill='red', width=2, arrow='last')
        self.canvas.create_text(x_axis_end[0] + 15, x_axis_end[1], text="X", fill='red', font=('Arial', 10, 'bold'))
        
        self.canvas.create_line(bx, by, y_axis_end[0], y_axis_end[1], fill='green', width=2, arrow='last')
        self.canvas.create_text(y_axis_end[0], y_axis_end[1] - 15, text="Y", fill='green', font=('Arial', 10, 'bold'))
        
        # Robot base
        bx, by = self.mm_to_canvas_arm(0, 0)
        self.canvas.create_rectangle(bx - 8, by - 8, bx + 8, by + 8, 
                                     fill='gray', outline='black', width=2)
        self.canvas.create_text(bx + 25, by + 15, text="Base", font=('Arial', 9, 'bold'))
        
        if not self.calibrated:
            self.canvas.create_text(400, 350, 
                                   text="Not Calibrated\n\nCalibrate all 5 points\nto enable page view", 
                                   font=('Arial', 14), fill='orange', justify='center')
            self.page_canvas_left = None
            self.page_canvas_top = None
            self.page_canvas_right = None
            self.page_canvas_bottom = None
        
        # Calibrated page area
        if self.calibrated:
            page_left = self.page_offset_x
            page_bottom = self.page_offset_y
            base_page_size = int(PAGE_WIDTH_MM * SCALE)
            page_size = int(base_page_size * self.page_visual_scale)
            
            self.page_canvas_left = page_left
            self.page_canvas_top = page_bottom - page_size
            self.page_canvas_right = page_left + page_size
            self.page_canvas_bottom = page_bottom
            
            # Drag handle
            self.canvas.create_rectangle(
                page_left, page_bottom - page_size - 25,
                page_left + page_size, page_bottom - page_size,
                fill='#a5d6a7', outline='green', width=1
            )
            self.canvas.create_text(page_left + page_size // 2, page_bottom - page_size - 12, 
                                   text="⣿ DRAG TO REPOSITION ⣿", font=('Arial', 9), fill='darkgreen')
            
            # Page rectangle
            self.canvas.create_rectangle(
                page_left, page_bottom - page_size,
                page_left + page_size, page_bottom,
                fill='#e8f5e9', outline='green', width=2
            )
            
            # Grid lines
            num_grid_lines = 9
            for i in range(num_grid_lines):
                pos = int((i / 8.0) * page_size)
                self.canvas.create_line(
                    page_left + pos, page_bottom - page_size,
                    page_left + pos, page_bottom,
                    fill='#c8e6c9', width=1
                )
                self.canvas.create_line(
                    page_left, page_bottom - pos,
                    page_left + page_size, page_bottom - pos,
                    fill='#c8e6c9', width=1
                )
            
            # Corner labels
            if self.page_rotation == 0:
                corners = [("(0,0)", page_left, page_bottom + 15),
                          ("(80,0)", page_left + page_size, page_bottom + 15),
                          ("(0,80)", page_left, page_bottom - page_size - 30),
                          ("(80,80)", page_left + page_size, page_bottom - page_size - 30)]
            elif self.page_rotation == 90:
                corners = [("(0,0)", page_left + page_size, page_bottom + 15),
                          ("(80,0)", page_left + page_size, page_bottom - page_size - 30),
                          ("(0,80)", page_left, page_bottom + 15),
                          ("(80,80)", page_left, page_bottom - page_size - 30)]
            elif self.page_rotation == 180:
                corners = [("(0,0)", page_left + page_size, page_bottom - page_size - 30),
                          ("(80,0)", page_left, page_bottom - page_size - 30),
                          ("(0,80)", page_left + page_size, page_bottom + 15),
                          ("(80,80)", page_left, page_bottom + 15)]
            elif self.page_rotation == 270:
                corners = [("(0,0)", page_left, page_bottom - page_size - 30),
                          ("(80,0)", page_left, page_bottom + 15),
                          ("(0,80)", page_left + page_size, page_bottom - page_size - 30),
                          ("(80,80)", page_left + page_size, page_bottom + 15)]
            
            for label, x, y in corners:
                self.canvas.create_text(x, y, text=label, font=('Arial', 9), fill='darkgreen')
            
            # Axis labels
            if self.page_rotation == 0:
                self.canvas.create_text(page_left + page_size // 2, page_bottom + 30, text="Page X (mm)", font=('Arial', 10, 'bold'), fill='green')
                self.canvas.create_text(page_left - 30, page_bottom - page_size // 2, text="Page Y (mm)", font=('Arial', 10, 'bold'), fill='green', angle=90)
            elif self.page_rotation == 90:
                self.canvas.create_text(page_left + page_size // 2, page_bottom + 30, text="Page Y (mm)", font=('Arial', 10, 'bold'), fill='green')
                self.canvas.create_text(page_left - 30, page_bottom - page_size // 2, text="Page X (mm)", font=('Arial', 10, 'bold'), fill='green', angle=90)
            elif self.page_rotation == 180:
                self.canvas.create_text(page_left + page_size // 2, page_bottom + 30, text="Page X (mm)", font=('Arial', 10, 'bold'), fill='green')
                self.canvas.create_text(page_left - 30, page_bottom - page_size // 2, text="Page Y (mm)", font=('Arial', 10, 'bold'), fill='green', angle=90)
            elif self.page_rotation == 270:
                self.canvas.create_text(page_left + page_size // 2, page_bottom + 30, text="Page Y (mm)", font=('Arial', 10, 'bold'), fill='green')
                self.canvas.create_text(page_left - 30, page_bottom - page_size // 2, text="Page X (mm)", font=('Arial', 10, 'bold'), fill='green', angle=90)
                
        # Target point
        if self.target_page_x is not None and self.calibrated and self.page_canvas_left is not None:
            page_size = self.page_canvas_right - self.page_canvas_left
            
            u_page = self.target_page_x / PAGE_WIDTH_MM
            v_page = self.target_page_y / PAGE_HEIGHT_MM
            
            if self.page_rotation == 0:
                u_vis = u_page
                v_vis = v_page
            elif self.page_rotation == 90:
                u_vis = 1 - v_page
                v_vis = u_page
            elif self.page_rotation == 180:
                u_vis = 1 - u_page
                v_vis = 1 - v_page
            elif self.page_rotation == 270:
                u_vis = v_page
                v_vis = 1 - u_page
            else:
                u_vis = u_page
                v_vis = v_page
            
            tcx = self.page_canvas_left + u_vis * page_size
            tcy = self.page_canvas_bottom - v_vis * page_size
            
            self.canvas.create_oval(tcx - 8, tcy - 8, tcx + 8, tcy + 8, 
                                   outline='red', width=2)
            self.canvas.create_line(tcx - 12, tcy, tcx + 12, tcy, fill='red', width=2)
            self.canvas.create_line(tcx, tcy - 12, tcx, tcy + 12, fill='red', width=2)
        
        # Current pen position on page
        if self.calibrated and self.page_canvas_left is not None:
            ee_x, ee_y = forward_kinematics(self.current_theta1, self.current_theta2)
            page_x, page_y = self.base_to_page(ee_x, ee_y)
            
            if page_x is not None and 0 <= page_x <= PAGE_WIDTH_MM and 0 <= page_y <= PAGE_HEIGHT_MM:
                page_size = self.page_canvas_right - self.page_canvas_left
                
                u_page = page_x / PAGE_WIDTH_MM
                v_page = page_y / PAGE_HEIGHT_MM
                
                if self.page_rotation == 0:
                    u_vis = u_page
                    v_vis = v_page
                elif self.page_rotation == 90:
                    u_vis = 1 - v_page
                    v_vis = u_page
                elif self.page_rotation == 180:
                    u_vis = 1 - u_page
                    v_vis = 1 - v_page
                elif self.page_rotation == 270:
                    u_vis = v_page
                    v_vis = 1 - u_page
                else:
                    u_vis = u_page
                    v_vis = v_page
                
                pen_cx = self.page_canvas_left + u_vis * page_size
                pen_cy = self.page_canvas_bottom - v_vis * page_size
                
                self.canvas.create_oval(pen_cx - 5, pen_cy - 5, pen_cx + 5, pen_cy + 5,
                                       fill='#ff9800', outline='black', width=1)
        
        self.draw_robot_arm()
        
    def draw_robot_arm(self):
        viz_theta2 = self.current_theta2 + self.viz_theta2_offset
        use_absolute = self.absolute_theta2_var is not None and self.absolute_theta2_var.get()
        
        if use_absolute:
            t1 = math.radians(self.current_theta1)
            t2 = math.radians(viz_theta2)
            
            base = (0, 0)
            elbow_x = L1 * math.cos(t1)
            elbow_y = L1 * math.sin(t1)
            elbow = (elbow_x, elbow_y)
            
            ee_x = elbow_x + L2 * math.cos(t2)
            ee_y = elbow_y + L2 * math.sin(t2)
            ee = (ee_x, ee_y)
        else:
            base, elbow, ee = get_joint_positions(self.current_theta1, viz_theta2)
        
        base_c = self.mm_to_canvas_arm(*base)
        elbow_c = self.mm_to_canvas_arm(*elbow)
        ee_c = self.mm_to_canvas_arm(*ee)
        
        # Link 1
        self.canvas.create_line(base_c[0], base_c[1], elbow_c[0], elbow_c[1], 
                               fill='#1976d2', width=10, capstyle='round')
        
        # Link 2
        self.canvas.create_line(elbow_c[0], elbow_c[1], ee_c[0], ee_c[1], 
                               fill='#f57c00', width=8, capstyle='round')
        
        # Joints
        self.canvas.create_oval(base_c[0] - 10, base_c[1] - 10, 
                               base_c[0] + 10, base_c[1] + 10,
                               fill='#0d47a1', outline='black', width=2)
        
        self.canvas.create_oval(elbow_c[0] - 8, elbow_c[1] - 8, 
                               elbow_c[0] + 8, elbow_c[1] + 8,
                               fill='#1565c0', outline='black', width=2)
        
        # End effector
        self.canvas.create_oval(ee_c[0] - 6, ee_c[1] - 6,
                               ee_c[0] + 6, ee_c[1] + 6,
                               fill='#e65100', outline='black', width=2)
        
        self.canvas.create_line(ee_c[0], ee_c[1], ee_c[0], ee_c[1] + 12,
                               fill='black', width=3, capstyle='round')
                               
    def update_status_display(self):
        self.current_theta1_label.configure(text=f"{self.current_theta1:.2f}°")
        self.current_theta2_label.configure(text=f"{self.current_theta2:.2f}°")
        self.target_theta1_label.configure(text=f"{self.target_theta1:.2f}°")
        self.target_theta2_label.configure(text=f"{self.target_theta2:.2f}°")
        
        use_absolute = self.absolute_theta2_var is not None and self.absolute_theta2_var.get()
        
        if use_absolute:
            t1 = math.radians(self.current_theta1)
            t2 = math.radians(self.current_theta2)
            elbow_x = L1 * math.cos(t1)
            elbow_y = L1 * math.sin(t1)
            ee_x = elbow_x + L2 * math.cos(t2)
            ee_y = elbow_y + L2 * math.sin(t2)
        else:
            ee_x, ee_y = forward_kinematics(self.current_theta1, self.current_theta2)
        
        self.ee_x_label.configure(text=f"{ee_x:.2f} mm")
        self.ee_y_label.configure(text=f"{ee_y:.2f} mm")
        
        if use_absolute:
            t1_tgt = math.radians(self.target_theta1)
            t2_tgt = math.radians(self.target_theta2)
            elbow_x_tgt = L1 * math.cos(t1_tgt)
            elbow_y_tgt = L1 * math.sin(t1_tgt)
            target_ee_x = elbow_x_tgt + L2 * math.cos(t2_tgt)
            target_ee_y = elbow_y_tgt + L2 * math.sin(t2_tgt)
        else:
            target_ee_x, target_ee_y = forward_kinematics(self.target_theta1, self.target_theta2)
        
        self.target_x_label.configure(text=f"{target_ee_x:.2f} mm")
        self.target_y_label.configure(text=f"{target_ee_y:.2f} mm")
        
        error = math.sqrt((ee_x - target_ee_x)**2 + (ee_y - target_ee_y)**2)
        if error < 1.0:
            self.error_label.configure(text=f"{error:.2f} mm", foreground="green")
        elif error < 5.0:
            self.error_label.configure(text=f"{error:.2f} mm", foreground="orange")
        else:
            self.error_label.configure(text=f"{error:.2f} mm", foreground="red")
        
        if self.calibrated:
            page_x, page_y = self.base_to_page(ee_x, ee_y)
            if page_x is not None:
                self.page_x_label.configure(text=f"{page_x:.2f} mm")
                self.page_y_label.configure(text=f"{page_y:.2f} mm")
            else:
                self.page_x_label.configure(text="-- mm")
                self.page_y_label.configure(text="-- mm")
        
        if self.done_a:
            self.motor_a_status.configure(text="Done", foreground="green")
        else:
            self.motor_a_status.configure(text="Moving", foreground="orange")
            
        if self.done_b:
            self.motor_b_status.configure(text="Done", foreground="green")
        else:
            self.motor_b_status.configure(text="Moving", foreground="orange")
            
        self.draw_workspace()
        
    def on_canvas_click(self, event):
        if not self.calibrated:
            messagebox.showinfo("Info", "Please complete 5-point calibration first.")
            return
        
        if self.page_canvas_left is None:
            return
        
        page_size = self.page_canvas_right - self.page_canvas_left
        
        # Check drag handle
        drag_handle_top = self.page_canvas_top - 25
        drag_handle_bottom = self.page_canvas_top
        
        if (self.page_canvas_left <= event.x <= self.page_canvas_right and
            drag_handle_top <= event.y <= drag_handle_bottom):
            self.dragging_page = True
            self.drag_start_x = event.x - self.page_offset_x
            self.drag_start_y = event.y - self.page_offset_y
            return
        
        # Check page click
        if (self.page_canvas_left <= event.x <= self.page_canvas_right and
            self.page_canvas_top <= event.y <= self.page_canvas_bottom):
            
            u = (event.x - self.page_canvas_left) / page_size
            v = (self.page_canvas_bottom - event.y) / page_size
            
            if self.page_rotation == 0:
                x_page = u * PAGE_WIDTH_MM
                y_page = v * PAGE_HEIGHT_MM
            elif self.page_rotation == 90:
                x_page = v * PAGE_WIDTH_MM
                y_page = (1 - u) * PAGE_HEIGHT_MM
            elif self.page_rotation == 180:
                x_page = (1 - u) * PAGE_WIDTH_MM
                y_page = (1 - v) * PAGE_HEIGHT_MM
            elif self.page_rotation == 270:
                x_page = (1 - v) * PAGE_WIDTH_MM
                y_page = u * PAGE_HEIGHT_MM
            else:
                x_page = u * PAGE_WIDTH_MM
                y_page = v * PAGE_HEIGHT_MM
            
            x_page = max(0, min(PAGE_WIDTH_MM, x_page))
            y_page = max(0, min(PAGE_HEIGHT_MM, y_page))
            
            self.manual_x_var.set(f"{x_page:.1f}")
            self.manual_y_var.set(f"{y_page:.1f}")
            
            self.move_to_page_coords(x_page, y_page)
        else:
            self.log(f"Click outside page area")
    
    def on_canvas_drag(self, event):
        if self.dragging_page:
            self.page_offset_x = event.x - self.drag_start_x
            self.page_offset_y = event.y - self.drag_start_y
            self.draw_workspace()
    
    def on_canvas_release(self, event):
        self.dragging_page = False
            
    def on_canvas_motion(self, event):
        if self.calibrated and self.page_canvas_left is not None:
            page_size = self.page_canvas_right - self.page_canvas_left
            
            drag_handle_top = self.page_canvas_top - 25
            drag_handle_bottom = self.page_canvas_top
            
            if (self.page_canvas_left <= event.x <= self.page_canvas_right and
                drag_handle_top <= event.y <= drag_handle_bottom):
                self.mouse_pos_label.configure(text="Drag to reposition page")
                return
            
            if (self.page_canvas_left <= event.x <= self.page_canvas_right and
                self.page_canvas_top <= event.y <= self.page_canvas_bottom):
                
                u = (event.x - self.page_canvas_left) / page_size
                v = (self.page_canvas_bottom - event.y) / page_size
                
                if self.page_rotation == 0:
                    x_page = u * PAGE_WIDTH_MM
                    y_page = v * PAGE_HEIGHT_MM
                elif self.page_rotation == 90:
                    x_page = v * PAGE_WIDTH_MM
                    y_page = (1 - u) * PAGE_HEIGHT_MM
                elif self.page_rotation == 180:
                    x_page = (1 - u) * PAGE_WIDTH_MM
                    y_page = (1 - v) * PAGE_HEIGHT_MM
                elif self.page_rotation == 270:
                    x_page = (1 - v) * PAGE_WIDTH_MM
                    y_page = u * PAGE_HEIGHT_MM
                else:
                    x_page = u * PAGE_WIDTH_MM
                    y_page = v * PAGE_HEIGHT_MM
                
                self.mouse_pos_label.configure(
                    text=f"Mouse: Page({x_page:.1f}, {y_page:.1f}) mm - Click to move")
            else:
                self.mouse_pos_label.configure(text="Mouse: Outside page area")
        else:
            x_base, y_base = self.canvas_to_mm(event.x, event.y)
            self.mouse_pos_label.configure(text=f"Mouse: Base({x_base:.1f}, {y_base:.1f}) - Calibrate first")
            
    def on_closing(self):
        self.running = False
        if self.ser:
            self.ser.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    style = ttk.Style()
    style.configure("Danger.TButton", foreground="red")
    
    app = RobotArmGUI(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()


if __name__ == "__main__":
    main()
