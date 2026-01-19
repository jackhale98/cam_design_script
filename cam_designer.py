"""
Cam Profile Designer
====================
A Python tool for designing cam mechanisms from desired follower motion specifications.

Specify the motion you want, and this tool outputs:
- Cam profile coordinates (pitch curve and actual cam surface)
- Motion diagrams (displacement, velocity, acceleration, jerk)
- Design requirements (pressure angle, radius of curvature)
- Interactive animation for verification

References:
- Norton, R.L. "Cam Design and Manufacturing Handbook" (the gold standard reference)
- Erdman & Sandor "Mechanism Design: Analysis and Synthesis"
- Chen, F.Y. "Mechanics and Design of Cam Mechanisms"

Free PDF resources:
- https://archive.org/details/camdesignmanufac0000nort (Norton's handbook)
- https://archive.org/details/mechanicsdesigno0000chen (Chen's textbook)
- https://btu.edu.eg/wp-content/uploads/2020/03/Introduction-to-mechanism-design_-with-computer-applications-PDFDrive.com-.pdf

Requires: Python 3.7+, numpy, matplotlib

Author: Generated for educational purposes
"""

from __future__ import annotations  # For Python 3.7-3.9 compatibility

import sys
if sys.version_info < (3, 7):
    raise RuntimeError("This module requires Python 3.7 or higher")

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle, FancyArrow
from dataclasses import dataclass
from typing import List, Tuple, Callable, Optional
from enum import Enum
import warnings


class MotionType(Enum):
    """Available motion laws for cam segments"""
    DWELL = "dwell"
    CYCLOIDAL = "cycloidal"
    MODIFIED_TRAPEZOIDAL = "modified_trapezoidal"
    MODIFIED_SINE = "modified_sine"
    POLYNOMIAL_345 = "polynomial_345"  # 3-4-5 polynomial
    POLYNOMIAL_4567 = "polynomial_4567"  # 4-5-6-7 polynomial
    SIMPLE_HARMONIC = "simple_harmonic"  # Has discontinuous acceleration - use with caution
    CONSTANT_VELOCITY = "constant_velocity"  # Has infinite acceleration at ends - use with caution


@dataclass
class MotionSegment:
    """Defines a single segment of the cam motion profile"""
    motion_type: MotionType
    duration_deg: float  # Angular duration in degrees
    displacement: float  # Total displacement (positive for rise, negative for fall, 0 for dwell)
    
    def __post_init__(self):
        if self.duration_deg <= 0:
            raise ValueError("Duration must be positive")


@dataclass 
class CamGeometry:
    """Defines the physical geometry of the cam mechanism"""
    base_radius: float  # Base circle radius (mm)
    roller_radius: float  # Follower roller radius (mm), 0 for flat-faced follower
    eccentricity: float = 0.0  # Offset of follower from cam center (mm), 0 for radial follower
    
    def __post_init__(self):
        if self.base_radius <= 0:
            raise ValueError("Base radius must be positive")
        if self.roller_radius < 0:
            raise ValueError("Roller radius cannot be negative")


@dataclass
class DesignRequirements:
    """Computed design requirements and constraints"""
    max_pressure_angle: float  # Maximum pressure angle (degrees)
    min_radius_of_curvature: float  # Minimum radius of curvature (mm)
    max_velocity: float  # Maximum follower velocity
    max_acceleration: float  # Maximum follower acceleration
    max_jerk: float  # Maximum follower jerk
    pressure_angle_ok: bool  # True if max pressure angle is acceptable (< 30°)
    curvature_ok: bool  # True if min radius of curvature is acceptable (> roller radius)
    warnings: List[str]  # List of design warnings


class MotionLaws:
    """
    Motion law functions for cam design.
    
    Each function returns (s, v, a, j) - displacement, velocity, acceleration, jerk
    as functions of normalized angle (0 to 1) and total displacement h.
    
    Velocities, accelerations, and jerks are in terms of angle (per radian).
    To convert to time: multiply v by omega, a by omega^2, j by omega^3.
    """
    
    @staticmethod
    def dwell(xi: np.ndarray, h: float) -> Tuple[np.ndarray, ...]:
        """Dwell - no motion"""
        zeros = np.zeros_like(xi)
        return zeros, zeros, zeros, zeros
    
    @staticmethod
    def cycloidal(xi: np.ndarray, h: float) -> Tuple[np.ndarray, ...]:
        """
        Cycloidal motion - excellent choice for high-speed cams.
        Zero velocity and acceleration at endpoints.
        """
        s = h * (xi - np.sin(2 * np.pi * xi) / (2 * np.pi))
        v = h * (1 - np.cos(2 * np.pi * xi))
        a = h * 2 * np.pi * np.sin(2 * np.pi * xi)
        j = h * (2 * np.pi)**2 * np.cos(2 * np.pi * xi)
        return s, v, a, j
    
    @staticmethod
    def modified_trapezoidal(xi: np.ndarray, h: float) -> Tuple[np.ndarray, ...]:
        """
        Modified trapezoidal motion - good balance of peak velocity and acceleration.
        Uses sinusoidal acceleration in the ramp portions.
        """
        s = np.zeros_like(xi)
        v = np.zeros_like(xi)
        a = np.zeros_like(xi)
        j = np.zeros_like(xi)
        
        # Segment boundaries
        b1, b2, b3 = 1/8, 3/8, 5/8
        
        # Constants for continuity
        Ca = 4 * np.pi * h / (np.pi + 4)
        Cv = h * (4 + np.pi) / (2 * (np.pi + 4))
        
        for i, x in enumerate(xi):
            if x <= b1:  # First sine ramp
                s[i] = Ca / (4 * np.pi) * (np.pi * x / b1 - np.sin(np.pi * x / b1))
                v[i] = Ca / 4 * (1 - np.cos(np.pi * x / b1))
                a[i] = Ca * np.pi / (4 * b1) * np.sin(np.pi * x / b1)
                j[i] = Ca * (np.pi / (4 * b1))**2 * np.cos(np.pi * x / b1)
            elif x <= b2:  # Constant acceleration
                dx = x - b1
                s[i] = Ca / (4 * np.pi) * np.pi / 2 + Ca / 2 * dx + Ca / (4 * np.pi) * (dx - b1) * np.pi
                v[i] = Ca / 2 + Ca * np.pi / 4 * (dx / b1)
                a[i] = Ca * np.pi / (4 * b1)
                j[i] = 0
            elif x <= 0.5:  # Second sine ramp (to peak velocity)
                dx = x - b2
                beta = 0.5 - b2
                s[i] = Cv * dx - Ca / (4 * np.pi * beta) * (np.sin(np.pi * dx / beta) - np.pi * dx / beta)
                v[i] = Cv - Ca / 4 * (np.cos(np.pi * dx / beta) - 1)
                a[i] = Ca * np.pi / (4 * beta) * np.sin(np.pi * dx / beta)
                j[i] = Ca * (np.pi / (4 * beta))**2 * np.cos(np.pi * dx / beta)
            elif x <= b3:  # Third sine ramp (deceleration begins)
                dx = x - 0.5
                beta = b3 - 0.5
                s[i] = h/2 + Cv * dx - Ca / (4 * np.pi * beta) * (np.sin(np.pi * dx / beta) - np.pi * dx / beta)
                v[i] = Cv + Ca / 4 * (np.cos(np.pi * dx / beta) - 1)
                a[i] = -Ca * np.pi / (4 * beta) * np.sin(np.pi * dx / beta)
                j[i] = -Ca * (np.pi / (4 * beta))**2 * np.cos(np.pi * dx / beta)
            else:  # Mirror of first half
                xm = 1 - x
                sm, vm, am, jm = MotionLaws.modified_trapezoidal(np.array([xm]), h)
                s[i] = h - sm[0]
                v[i] = vm[0]
                a[i] = -am[0]
                j[i] = jm[0]
        
        return s, v, a, j
    
    @staticmethod
    def modified_sine(xi: np.ndarray, h: float) -> Tuple[np.ndarray, ...]:
        """
        Modified sine motion - lower peak acceleration than cycloidal.
        """
        s = np.zeros_like(xi)
        v = np.zeros_like(xi)
        a = np.zeros_like(xi)
        j = np.zeros_like(xi)
        
        for i, x in enumerate(xi):
            if x <= 1/8:
                phi = 4 * np.pi * x
                s[i] = h * (x/2 - np.sin(phi)/(8*np.pi))
                v[i] = h * (1 - np.cos(phi)) / 2
                a[i] = h * 2 * np.pi * np.sin(phi)
                j[i] = h * (2*np.pi)**2 * np.cos(phi)
            elif x <= 3/8:
                phi = 2 * np.pi * (x - 1/8)
                s[i] = h * (x/2 + (1 - np.cos(phi))/(4*np.pi) - 1/(8*np.pi))
                v[i] = h * (1 + np.sin(phi)) / 2
                a[i] = h * np.pi * np.cos(phi)
                j[i] = -h * np.pi**2 * np.sin(phi)
            elif x <= 5/8:
                phi = 2 * np.pi * (x - 3/8)
                s[i] = h * (x/2 + (1 + np.sin(phi))/(4*np.pi))
                v[i] = h * (1 + np.cos(phi)) / 2
                a[i] = -h * np.pi * np.sin(phi)
                j[i] = -h * np.pi**2 * np.cos(phi)
            elif x <= 7/8:
                phi = 2 * np.pi * (x - 5/8)
                s[i] = h * (x/2 + np.cos(phi)/(4*np.pi) + 1/(8*np.pi))
                v[i] = h * (1 - np.sin(phi)) / 2
                a[i] = -h * np.pi * np.cos(phi)
                j[i] = h * np.pi**2 * np.sin(phi)
            else:
                phi = 4 * np.pi * (x - 7/8)
                s[i] = h * (x/2 + np.sin(phi)/(8*np.pi))
                v[i] = h * (1 + np.cos(phi)) / 2
                a[i] = -h * 2 * np.pi * np.sin(phi)
                j[i] = -h * (2*np.pi)**2 * np.cos(phi)
        
        return s, v, a, j
    
    @staticmethod
    def polynomial_345(xi: np.ndarray, h: float) -> Tuple[np.ndarray, ...]:
        """
        3-4-5 Polynomial motion.
        Zero velocity and acceleration at endpoints.
        s = h * (10*xi^3 - 15*xi^4 + 6*xi^5)
        """
        s = h * (10 * xi**3 - 15 * xi**4 + 6 * xi**5)
        v = h * (30 * xi**2 - 60 * xi**3 + 30 * xi**4)
        a = h * (60 * xi - 180 * xi**2 + 120 * xi**3)
        j = h * (60 - 360 * xi + 360 * xi**2)
        return s, v, a, j
    
    @staticmethod
    def polynomial_4567(xi: np.ndarray, h: float) -> Tuple[np.ndarray, ...]:
        """
        4-5-6-7 Polynomial motion.
        Zero velocity, acceleration, and jerk at endpoints.
        s = h * (35*xi^4 - 84*xi^5 + 70*xi^6 - 20*xi^7)
        """
        s = h * (35 * xi**4 - 84 * xi**5 + 70 * xi**6 - 20 * xi**7)
        v = h * (140 * xi**3 - 420 * xi**4 + 420 * xi**5 - 140 * xi**6)
        a = h * (420 * xi**2 - 1680 * xi**3 + 2100 * xi**4 - 840 * xi**5)
        j = h * (840 * xi - 5040 * xi**2 + 8400 * xi**3 - 4200 * xi**4)
        return s, v, a, j
    
    @staticmethod
    def simple_harmonic(xi: np.ndarray, h: float) -> Tuple[np.ndarray, ...]:
        """
        Simple harmonic motion.
        WARNING: Has discontinuous acceleration at endpoints - causes vibration.
        Only use for low-speed applications.
        """
        s = h * (1 - np.cos(np.pi * xi)) / 2
        v = h * np.pi * np.sin(np.pi * xi) / 2
        a = h * (np.pi**2) * np.cos(np.pi * xi) / 2
        j = -h * (np.pi**3) * np.sin(np.pi * xi) / 2
        return s, v, a, j
    
    @staticmethod
    def constant_velocity(xi: np.ndarray, h: float) -> Tuple[np.ndarray, ...]:
        """
        Constant velocity (linear) motion.
        WARNING: Has infinite acceleration at endpoints - NEVER use for dynamic applications.
        Only suitable for very slow speeds with long dwell transitions.
        """
        s = h * xi
        v = h * np.ones_like(xi)
        a = np.zeros_like(xi)
        j = np.zeros_like(xi)
        # Note: Actual impulses at endpoints are not represented here
        return s, v, a, j
    
    @staticmethod
    def get_motion_function(motion_type: MotionType) -> Callable:
        """Return the motion function for a given motion type"""
        motion_functions = {
            MotionType.DWELL: MotionLaws.dwell,
            MotionType.CYCLOIDAL: MotionLaws.cycloidal,
            MotionType.MODIFIED_TRAPEZOIDAL: MotionLaws.modified_trapezoidal,
            MotionType.MODIFIED_SINE: MotionLaws.modified_sine,
            MotionType.POLYNOMIAL_345: MotionLaws.polynomial_345,
            MotionType.POLYNOMIAL_4567: MotionLaws.polynomial_4567,
            MotionType.SIMPLE_HARMONIC: MotionLaws.simple_harmonic,
            MotionType.CONSTANT_VELOCITY: MotionLaws.constant_velocity,
        }
        return motion_functions[motion_type]


class CamDesigner:
    """
    Main cam design class.
    
    Usage:
        1. Create geometry: CamGeometry(base_radius, roller_radius, eccentricity)
        2. Define motion segments: List of MotionSegment objects
        3. Create designer: CamDesigner(geometry, segments)
        4. Get results: designer.get_profile(), designer.get_motion_data(), etc.
        5. Visualize: designer.plot_motion(), designer.animate()
    """
    
    def __init__(self, geometry: CamGeometry, segments: List[MotionSegment], 
                 resolution: int = 360):
        """
        Initialize the cam designer.
        
        Args:
            geometry: CamGeometry object defining physical dimensions
            segments: List of MotionSegment objects defining desired motion
            resolution: Number of points per full rotation (default 360 = 1° increments)
        """
        self.geometry = geometry
        self.segments = segments
        self.resolution = resolution
        
        # Validate segments sum to 360°
        total_duration = sum(seg.duration_deg for seg in segments)
        if not np.isclose(total_duration, 360):
            raise ValueError(f"Segment durations must sum to 360°, got {total_duration}°")
        
        # Compute motion profile
        self._compute_motion()
        self._compute_cam_profile()
        self._compute_design_requirements()
    
    def _compute_motion(self):
        """Compute follower motion (s, v, a, j) for all angles"""
        self.theta = np.linspace(0, 2*np.pi, self.resolution, endpoint=False)
        self.theta_deg = np.degrees(self.theta)
        
        self.s = np.zeros(self.resolution)  # Displacement
        self.v = np.zeros(self.resolution)  # Velocity (per radian)
        self.a = np.zeros(self.resolution)  # Acceleration (per radian^2)
        self.j = np.zeros(self.resolution)  # Jerk (per radian^3)
        
        current_angle = 0
        current_displacement = 0
        
        for segment in self.segments:
            # Find indices for this segment
            start_angle = current_angle
            end_angle = current_angle + np.radians(segment.duration_deg)
            
            mask = (self.theta >= start_angle) & (self.theta < end_angle)
            segment_theta = self.theta[mask]
            
            if len(segment_theta) == 0:
                current_angle = end_angle
                continue
            
            # Normalize to 0-1 for this segment
            beta = np.radians(segment.duration_deg)
            xi = (segment_theta - start_angle) / beta
            
            # Get motion values
            motion_func = MotionLaws.get_motion_function(segment.motion_type)
            s_seg, v_seg, a_seg, j_seg = motion_func(xi, segment.displacement)
            
            # Scale derivatives by segment duration
            # v is ds/d(theta), so divide by beta
            # a is dv/d(theta), so divide by beta^2
            # j is da/d(theta), so divide by beta^3
            self.s[mask] = current_displacement + s_seg
            self.v[mask] = v_seg / beta
            self.a[mask] = a_seg / beta**2
            self.j[mask] = j_seg / beta**3
            
            current_displacement += segment.displacement
            current_angle = end_angle
    
    def _compute_cam_profile(self):
        """Compute cam profile coordinates (pitch curve and cam surface)"""
        Rb = self.geometry.base_radius
        Rr = self.geometry.roller_radius
        e = self.geometry.eccentricity
        
        # Pitch curve radius (center of roller path)
        # Prime circle = base circle + roller radius
        # Pitch curve = prime circle + displacement
        self.pitch_radius = Rb + Rr + self.s
        
        # For radial roller follower (e=0), pitch curve in Cartesian:
        # The follower moves radially, so at angle theta, the roller center is at:
        # x = (Rb + s) * cos(theta)  [but this is wrong - cam rotates, follower is fixed]
        
        # Correct formulation: cam rotates, follower moves vertically
        # Transform to cam-fixed coordinates
        
        # Pressure angle calculation
        # phi = atan(ds/dtheta / (Rb + s)) for radial follower
        # For offset follower: more complex
        
        if e == 0:  # Radial follower
            # ds/dtheta in dimensional form
            ds_dtheta = self.v  # Already per radian
            
            # Pressure angle
            self.pressure_angle = np.arctan2(ds_dtheta, self.pitch_radius)
            self.pressure_angle_deg = np.degrees(self.pressure_angle)
            
            # Pitch curve coordinates (in cam-fixed frame, cam rotating CCW)
            # Follower is along positive Y axis
            self.pitch_x = self.pitch_radius * np.sin(self.theta)
            self.pitch_y = self.pitch_radius * np.cos(self.theta)
            
            # Cam surface coordinates (offset by roller radius along inward normal)
            # Need to compute the normal direction to the pitch curve
            
            # Tangent vector (derivative of pitch curve)
            dx_dtheta = np.gradient(self.pitch_x, self.theta)
            dy_dtheta = np.gradient(self.pitch_y, self.theta)
            
            # Normal vector (perpendicular to tangent, pointing inward)
            tangent_mag = np.sqrt(dx_dtheta**2 + dy_dtheta**2)
            nx = dy_dtheta / tangent_mag  # Rotate tangent 90° CW for inward normal
            ny = -dx_dtheta / tangent_mag
            
            # Cam surface (offset inward by roller radius)
            # Adding along inward normal moves toward cam center
            self.cam_x = self.pitch_x + Rr * nx
            self.cam_y = self.pitch_y + Rr * ny
            
            # Radius of curvature of pitch curve
            d2x_dtheta2 = np.gradient(dx_dtheta, self.theta)
            d2y_dtheta2 = np.gradient(dy_dtheta, self.theta)
            
            curvature = (dx_dtheta * d2y_dtheta2 - dy_dtheta * d2x_dtheta2) / tangent_mag**3
            self.radius_of_curvature = np.where(np.abs(curvature) > 1e-10, 
                                                 1 / curvature, 
                                                 np.inf)
            
        else:  # Offset follower
            # More complex formulation needed
            # Placeholder - implement if needed
            warnings.warn("Offset follower not fully implemented, using radial approximation")
            self._compute_cam_profile_radial_approx()
    
    def _compute_cam_profile_radial_approx(self):
        """Fallback for offset follower - uses radial approximation"""
        Rb = self.geometry.base_radius
        Rr = self.geometry.roller_radius
        
        # Prime circle = base + roller, pitch curve = prime circle + displacement
        self.pitch_radius = Rb + Rr + self.s
        self.pitch_x = self.pitch_radius * np.sin(self.theta)
        self.pitch_y = self.pitch_radius * np.cos(self.theta)
        
        # Simplified cam surface (radial offset inward)
        cam_radius = self.pitch_radius - Rr  # = Rb + s
        self.cam_x = cam_radius * np.sin(self.theta)
        self.cam_y = cam_radius * np.cos(self.theta)
        
        self.pressure_angle = np.arctan2(self.v, self.pitch_radius)
        self.pressure_angle_deg = np.degrees(self.pressure_angle)
        self.radius_of_curvature = self.pitch_radius * np.ones_like(self.theta)
    
    def _compute_design_requirements(self):
        """Analyze design and check constraints"""
        warnings_list = []
        
        # Maximum pressure angle
        max_pa = np.max(np.abs(self.pressure_angle_deg))
        pa_ok = max_pa <= 30
        if not pa_ok:
            warnings_list.append(f"Pressure angle ({max_pa:.1f}°) exceeds 30° limit. "
                                "Consider increasing base radius.")
        
        # Minimum radius of curvature (only positive/convex sections can undercut)
        # Negative curvature = concave = no undercutting concern
        positive_roc = self.radius_of_curvature[self.radius_of_curvature > 0]
        if len(positive_roc) > 0:
            min_roc = np.min(positive_roc)
        else:
            min_roc = np.inf  # All concave, no undercutting possible
        
        roc_ok = min_roc > self.geometry.roller_radius
        if not roc_ok:
            warnings_list.append(f"Min radius of curvature ({min_roc:.2f} mm) at convex section "
                                f"is less than roller radius ({self.geometry.roller_radius} mm). "
                                "Cam will have undercutting!")
        
        # Check for problematic motion laws
        for seg in self.segments:
            if seg.motion_type == MotionType.SIMPLE_HARMONIC and seg.displacement != 0:
                warnings_list.append("Simple harmonic motion has acceleration discontinuity. "
                                   "Consider cycloidal or polynomial instead.")
            if seg.motion_type == MotionType.CONSTANT_VELOCITY and seg.displacement != 0:
                warnings_list.append("Constant velocity motion has infinite acceleration at endpoints. "
                                   "Only use for very slow applications.")
        
        self.design_requirements = DesignRequirements(
            max_pressure_angle=max_pa,
            min_radius_of_curvature=min_roc,
            max_velocity=np.max(np.abs(self.v)),
            max_acceleration=np.max(np.abs(self.a)),
            max_jerk=np.max(np.abs(self.j)),
            pressure_angle_ok=pa_ok,
            curvature_ok=roc_ok,
            warnings=warnings_list
        )
    
    def get_profile(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """
        Get cam profile coordinates.
        
        Returns:
            cam_x: X coordinates of cam surface
            cam_y: Y coordinates of cam surface
            pitch_x: X coordinates of pitch curve (roller center path)
            pitch_y: Y coordinates of pitch curve
        """
        return self.cam_x, self.cam_y, self.pitch_x, self.pitch_y
    
    def get_motion_data(self) -> Tuple[np.ndarray, ...]:
        """
        Get motion profile data.
        
        Returns:
            theta_deg: Cam angles in degrees
            s: Follower displacement
            v: Follower velocity (per radian)
            a: Follower acceleration (per radian^2)
            j: Follower jerk (per radian^3)
        """
        return self.theta_deg, self.s, self.v, self.a, self.j
    
    def print_design_summary(self):
        """Print a summary of the design and any warnings"""
        print("\n" + "="*60)
        print("CAM DESIGN SUMMARY")
        print("="*60)
        
        print("\n--- Geometry ---")
        print(f"Base circle radius: {self.geometry.base_radius:.2f} mm")
        print(f"Roller radius: {self.geometry.roller_radius:.2f} mm")
        print(f"Eccentricity: {self.geometry.eccentricity:.2f} mm")
        
        print("\n--- Motion Profile ---")
        for i, seg in enumerate(self.segments):
            print(f"Segment {i+1}: {seg.motion_type.value}, "
                  f"{seg.duration_deg:.1f}°, displacement: {seg.displacement:.2f} mm")
        
        print("\n--- Design Requirements ---")
        req = self.design_requirements
        print(f"Max pressure angle: {req.max_pressure_angle:.2f}° "
              f"({'OK' if req.pressure_angle_ok else 'EXCEEDS LIMIT'})")
        print(f"Min radius of curvature: {req.min_radius_of_curvature:.2f} mm "
              f"({'OK' if req.curvature_ok else 'UNDERCUTTING'})")
        print(f"Max velocity: {req.max_velocity:.4f} mm/rad")
        print(f"Max acceleration: {req.max_acceleration:.4f} mm/rad²")
        print(f"Max jerk: {req.max_jerk:.4f} mm/rad³")
        
        if req.warnings:
            print("\n--- WARNINGS ---")
            for warning in req.warnings:
                print(f"⚠ {warning}")
        else:
            print("\n✓ Design meets all constraints")
        
        print("="*60 + "\n")
    
    def export_coordinates(self, filename: str, format: str = 'csv'):
        """
        Export cam coordinates to file.
        
        Args:
            filename: Output filename
            format: 'csv', 'txt', 'solidworks', or 'dxf'
        """
        if format == 'csv':
            header = "theta_deg,cam_x,cam_y,pitch_x,pitch_y,displacement,pressure_angle_deg"
            data = np.column_stack([
                self.theta_deg, self.cam_x, self.cam_y,
                self.pitch_x, self.pitch_y, self.s, self.pressure_angle_deg
            ])
            np.savetxt(filename, data, delimiter=',', header=header, comments='')
        
        elif format == 'solidworks':
            # SolidWorks XYZ curve format (Insert > Curve > Curve Through XYZ Points)
            # Format: X Y Z (space or tab separated, one point per line)
            # Close the curve by repeating first point at end
            cam_x_closed = np.append(self.cam_x, self.cam_x[0])
            cam_y_closed = np.append(self.cam_y, self.cam_y[0])
            cam_z = np.zeros_like(cam_x_closed)  # 2D profile at Z=0
            
            data = np.column_stack([cam_x_closed, cam_y_closed, cam_z])
            
            # SolidWorks prefers .sldcrv or .txt extension
            np.savetxt(filename, data, fmt='%.6f', delimiter='\t')
            print(f"SolidWorks curve file saved: {filename}")
            print("Import in SolidWorks: Insert → Curve → Curve Through XYZ Points")
            print("Then: Create sketch, Convert Entities, Extrude")
        
        elif format == 'dxf':
            # Export as DXF (requires ezdxf: pip install ezdxf)
            try:
                import ezdxf
                doc = ezdxf.new('R2010')
                msp = doc.modelspace()
                
                # Create closed polyline for cam surface
                points = list(zip(self.cam_x, self.cam_y))
                points.append(points[0])  # Close the curve
                msp.add_lwpolyline(points, close=True)
                
                # Optionally add pitch curve as reference (on different layer)
                doc.layers.add('PITCH_CURVE', color=5)  # Blue
                pitch_points = list(zip(self.pitch_x, self.pitch_y))
                pitch_points.append(pitch_points[0])
                msp.add_lwpolyline(pitch_points, close=True, 
                                   dxfattribs={'layer': 'PITCH_CURVE'})
                
                # Add base circle
                doc.layers.add('BASE_CIRCLE', color=3)  # Green
                msp.add_circle((0, 0), self.geometry.base_radius,
                              dxfattribs={'layer': 'BASE_CIRCLE'})
                
                # Add center point
                msp.add_point((0, 0))
                
                doc.saveas(filename)
                print(f"DXF file saved: {filename}")
                print("Import in SolidWorks: File → Open → select DXF")
            except ImportError:
                print("DXF export requires ezdxf: pip install ezdxf")
                return
        
        else:  # txt format
            with open(filename, 'w') as f:
                f.write("Cam Profile Coordinates\n")
                f.write(f"Base radius: {self.geometry.base_radius} mm\n")
                f.write(f"Roller radius: {self.geometry.roller_radius} mm\n\n")
                f.write("theta(deg)\tcam_x\t\tcam_y\t\tpitch_x\t\tpitch_y\n")
                for i in range(len(self.theta_deg)):
                    f.write(f"{self.theta_deg[i]:.1f}\t\t{self.cam_x[i]:.4f}\t\t"
                           f"{self.cam_y[i]:.4f}\t\t{self.pitch_x[i]:.4f}\t\t"
                           f"{self.pitch_y[i]:.4f}\n")
        
        print(f"Coordinates exported to {filename}")
    
    def plot_motion(self, figsize: Tuple[int, int] = (12, 10)) -> plt.Figure:
        """
        Plot motion diagrams (SVAJ - displacement, velocity, acceleration, jerk).
        
        Returns:
            matplotlib Figure object
        """
        fig, axes = plt.subplots(4, 1, figsize=figsize, sharex=True)
        
        titles = ['Displacement (mm)', 'Velocity (mm/rad)', 
                  'Acceleration (mm/rad²)', 'Jerk (mm/rad³)']
        data = [self.s, self.v, self.a, self.j]
        colors = ['blue', 'green', 'red', 'purple']
        
        for ax, title, y, color in zip(axes, titles, data, colors):
            ax.plot(self.theta_deg, y, color=color, linewidth=1.5)
            ax.set_ylabel(title)
            ax.grid(True, alpha=0.3)
            ax.axhline(y=0, color='black', linewidth=0.5)
            
            # Mark segment boundaries
            current_angle = 0
            for seg in self.segments:
                current_angle += seg.duration_deg
                if current_angle < 360:
                    ax.axvline(x=current_angle, color='gray', 
                              linestyle='--', alpha=0.5)
        
        axes[-1].set_xlabel('Cam Angle (degrees)')
        axes[0].set_title('SVAJ Motion Diagrams')
        
        plt.tight_layout()
        return fig
    
    def plot_profile(self, figsize: Tuple[int, int] = (10, 10)) -> plt.Figure:
        """
        Plot cam profile showing cam surface, pitch curve, and base circle.
        
        Returns:
            matplotlib Figure object
        """
        fig, ax = plt.subplots(figsize=figsize)
        
        # Base circle
        theta_circle = np.linspace(0, 2*np.pi, 100)
        base_x = self.geometry.base_radius * np.cos(theta_circle)
        base_y = self.geometry.base_radius * np.sin(theta_circle)
        ax.plot(base_x, base_y, 'g--', label='Base circle', linewidth=1)
        
        # Pitch curve
        ax.plot(self.pitch_x, self.pitch_y, 'b-', label='Pitch curve', linewidth=1)
        
        # Cam surface
        ax.plot(self.cam_x, self.cam_y, 'r-', label='Cam surface', linewidth=2)
        
        # Center point
        ax.plot(0, 0, 'ko', markersize=5)
        
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.legend()
        ax.set_xlabel('X (mm)')
        ax.set_ylabel('Y (mm)')
        ax.set_title('Cam Profile')
        
        # Add scale info
        max_radius = np.max(self.pitch_radius) + self.geometry.roller_radius
        ax.set_xlim(-max_radius*1.1, max_radius*1.1)
        ax.set_ylim(-max_radius*1.1, max_radius*1.1)
        
        return fig
    
    def plot_pressure_angle(self, figsize: Tuple[int, int] = (10, 4)) -> plt.Figure:
        """
        Plot pressure angle vs cam angle.
        
        Returns:
            matplotlib Figure object
        """
        fig, ax = plt.subplots(figsize=figsize)
        
        ax.plot(self.theta_deg, self.pressure_angle_deg, 'b-', linewidth=1.5)
        ax.axhline(y=30, color='r', linestyle='--', label='30° limit')
        ax.axhline(y=-30, color='r', linestyle='--')
        ax.axhline(y=0, color='black', linewidth=0.5)
        
        ax.set_xlabel('Cam Angle (degrees)')
        ax.set_ylabel('Pressure Angle (degrees)')
        ax.set_title('Pressure Angle Distribution')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        return fig
    
    def animate(self, interval: int = 50, save_file: Optional[str] = None) -> FuncAnimation:
        """
        Create animation of cam mechanism in operation.
        
        Args:
            interval: Time between frames in milliseconds
            save_file: If provided, save animation to this file (e.g., 'cam_animation.gif')
        
        Returns:
            matplotlib FuncAnimation object
        """
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
        
        # Setup cam profile plot (ax1)
        max_radius = np.max(self.pitch_radius) + self.geometry.roller_radius + 10
        ax1.set_xlim(-max_radius*1.1, max_radius*1.1)
        ax1.set_ylim(-max_radius*1.1, max_radius*1.1)
        ax1.set_aspect('equal')
        ax1.grid(True, alpha=0.3)
        ax1.set_title('Cam Mechanism Animation')
        ax1.set_xlabel('X (mm)')
        ax1.set_ylabel('Y (mm)')
        
        # Static elements
        ax1.plot(0, 0, 'ko', markersize=5)  # Center
        
        # Cam surface (will rotate)
        cam_line, = ax1.plot([], [], 'r-', linewidth=2, label='Cam')
        
        # Pitch curve (will rotate)
        pitch_line, = ax1.plot([], [], 'b--', linewidth=1, alpha=0.5, label='Pitch curve')
        
        # Follower
        follower_body, = ax1.plot([], [], 'k-', linewidth=3)
        roller = Circle((0, 0), self.geometry.roller_radius, fill=False, 
                        edgecolor='green', linewidth=2)
        ax1.add_patch(roller)
        
        # Follower guide
        guide_width = 20
        ax1.plot([-guide_width/2, -guide_width/2], [0, max_radius*1.5], 'k-', linewidth=1)
        ax1.plot([guide_width/2, guide_width/2], [0, max_radius*1.5], 'k-', linewidth=1)
        
        ax1.legend(loc='upper right')
        
        # Setup motion plot (ax2)
        ax2.set_xlim(0, 360)
        ax2.set_ylim(min(self.s) - 5, max(self.s) + 5)
        ax2.set_xlabel('Cam Angle (degrees)')
        ax2.set_ylabel('Follower Displacement (mm)')
        ax2.set_title('Follower Motion')
        ax2.grid(True, alpha=0.3)
        
        # Plot full motion curve
        ax2.plot(self.theta_deg, self.s, 'b-', alpha=0.3, linewidth=1)
        
        # Current position marker
        position_marker, = ax2.plot([], [], 'ro', markersize=10)
        
        # Angle text
        angle_text = ax1.text(0.02, 0.98, '', transform=ax1.transAxes, 
                             fontsize=12, verticalalignment='top')
        
        def init():
            cam_line.set_data([], [])
            pitch_line.set_data([], [])
            follower_body.set_data([], [])
            roller.center = (0, self.geometry.base_radius + self.geometry.roller_radius)
            position_marker.set_data([], [])
            angle_text.set_text('')
            return cam_line, pitch_line, follower_body, roller, position_marker, angle_text
        
        def update(frame):
            # Rotate cam (cam rotates, follower is stationary reference frame)
            theta_rot = self.theta[frame]
            cos_t, sin_t = np.cos(theta_rot), np.sin(theta_rot)
            
            # Rotate cam surface
            rot_cam_x = self.cam_x * cos_t - self.cam_y * sin_t
            rot_cam_y = self.cam_x * sin_t + self.cam_y * cos_t
            cam_line.set_data(rot_cam_x, rot_cam_y)
            
            # Rotate pitch curve
            rot_pitch_x = self.pitch_x * cos_t - self.pitch_y * sin_t
            rot_pitch_y = self.pitch_x * sin_t + self.pitch_y * cos_t
            pitch_line.set_data(rot_pitch_x, rot_pitch_y)
            
            # Update follower position (moves along Y axis)
            follower_y = self.geometry.base_radius + self.s[frame]
            roller_center_y = follower_y + self.geometry.roller_radius
            
            roller.center = (0, roller_center_y)
            
            # Follower body (stem)
            follower_body.set_data([0, 0], [roller_center_y + self.geometry.roller_radius, 
                                            max_radius * 1.3])
            
            # Update motion plot marker
            position_marker.set_data([self.theta_deg[frame]], [self.s[frame]])
            
            # Update angle text
            angle_text.set_text(f'Cam Angle: {self.theta_deg[frame]:.1f}°\n'
                               f'Displacement: {self.s[frame]:.2f} mm')
            
            return cam_line, pitch_line, follower_body, roller, position_marker, angle_text
        
        anim = FuncAnimation(fig, update, frames=self.resolution, 
                            init_func=init, interval=interval, blit=True)
        
        if save_file:
            print(f"Saving animation to {save_file}...")
            anim.save(save_file, writer='pillow', fps=1000//interval)
            print("Animation saved.")
        
        plt.tight_layout()
        return anim


def create_example_cam():
    """
    Example: Design a double-dwell cam with rise-dwell-fall-dwell motion.
    
    This is a common industrial cam profile used for:
    - Pick and place mechanisms
    - Indexing tables
    - Assembly machines
    """
    # Define geometry
    geometry = CamGeometry(
        base_radius=50,      # 50 mm base circle
        roller_radius=10,    # 10 mm roller follower
        eccentricity=0       # Radial follower (no offset)
    )
    
    # Define motion: Rise 90° → Dwell 90° → Fall 90° → Dwell 90°
    # Total lift: 25 mm
    segments = [
        MotionSegment(MotionType.CYCLOIDAL, 90, 25),      # Rise 25mm over 90°
        MotionSegment(MotionType.DWELL, 90, 0),           # Dwell at top
        MotionSegment(MotionType.CYCLOIDAL, 90, -25),     # Fall 25mm over 90°
        MotionSegment(MotionType.DWELL, 90, 0),           # Dwell at bottom
    ]
    
    # Create designer
    cam = CamDesigner(geometry, segments, resolution=360)
    
    return cam


def create_single_dwell_cam():
    """
    Example: Single-dwell cam (rise-fall-dwell).
    
    Used when only one dwell period is needed.
    """
    geometry = CamGeometry(
        base_radius=40,
        roller_radius=8,
        eccentricity=0
    )
    
    # Rise-Fall-Dwell configuration
    segments = [
        MotionSegment(MotionType.MODIFIED_SINE, 120, 20),   # Rise 
        MotionSegment(MotionType.MODIFIED_SINE, 120, -20),  # Fall
        MotionSegment(MotionType.DWELL, 120, 0),            # Dwell
    ]
    
    cam = CamDesigner(geometry, segments, resolution=360)
    return cam


def create_asymmetric_cam():
    """
    Example: Asymmetric cam with different rise and fall rates.
    
    Useful when you need quick rise and slow fall (or vice versa).
    """
    geometry = CamGeometry(
        base_radius=60,
        roller_radius=12,
        eccentricity=0
    )
    
    segments = [
        MotionSegment(MotionType.POLYNOMIAL_4567, 60, 30),   # Quick rise
        MotionSegment(MotionType.DWELL, 60, 0),              # Dwell at top
        MotionSegment(MotionType.CYCLOIDAL, 180, -30),       # Slow fall
        MotionSegment(MotionType.DWELL, 60, 0),              # Dwell at bottom
    ]
    
    cam = CamDesigner(geometry, segments, resolution=360)
    return cam


def interactive_design():
    """
    Interactive cam design - prompts user for inputs.
    """
    print("\n" + "="*60)
    print("INTERACTIVE CAM DESIGNER")
    print("="*60)
    
    # Get geometry
    print("\n--- Cam Geometry ---")
    base_radius = float(input("Base circle radius (mm) [default: 50]: ") or "50")
    roller_radius = float(input("Roller radius (mm) [default: 10]: ") or "10")
    
    geometry = CamGeometry(base_radius, roller_radius)
    
    # Get motion segments
    print("\n--- Motion Profile ---")
    print("Enter motion segments. Total must equal 360°.")
    print("Available motion types:")
    for mt in MotionType:
        print(f"  {mt.name}: {mt.value}")
    
    segments = []
    total_angle = 0
    
    while total_angle < 360:
        print(f"\n[Remaining angle: {360 - total_angle}°]")
        
        motion_name = input("Motion type (or 'done'): ").upper()
        if motion_name == 'DONE':
            if total_angle < 360:
                # Add final dwell
                segments.append(MotionSegment(MotionType.DWELL, 360 - total_angle, 0))
            break
        
        try:
            motion_type = MotionType[motion_name]
        except KeyError:
            print(f"Unknown motion type. Choose from: {[mt.name for mt in MotionType]}")
            continue
        
        duration = float(input("Duration (degrees): "))
        displacement = float(input("Displacement (mm, negative for fall): "))
        
        segments.append(MotionSegment(motion_type, duration, displacement))
        total_angle += duration
    
    # Create and analyze
    cam = CamDesigner(geometry, segments)
    cam.print_design_summary()
    
    return cam


# Main execution
if __name__ == "__main__":
    print("Cam Profile Designer")
    print("="*40)
    
    # Create example cam
    print("\nCreating example double-dwell cam...")
    cam = create_example_cam()
    
    # Print summary
    cam.print_design_summary()
    
    # Export coordinates
    cam.export_coordinates("cam_coordinates.csv")
    
    # Create plots
    print("Generating plots...")
    
    # Motion diagrams
    fig_motion = cam.plot_motion()
    fig_motion.savefig("motion_diagrams.png", dpi=150, bbox_inches='tight')
    print("Saved: motion_diagrams.png")
    
    # Cam profile
    fig_profile = cam.plot_profile()
    fig_profile.savefig("cam_profile.png", dpi=150, bbox_inches='tight')
    print("Saved: cam_profile.png")
    
    # Pressure angle
    fig_pressure = cam.plot_pressure_angle()
    fig_pressure.savefig("pressure_angle.png", dpi=150, bbox_inches='tight')
    print("Saved: pressure_angle.png")
    
    # Animation
    print("\nGenerating animation (this may take a moment)...")
    anim = cam.animate(interval=30, save_file="cam_animation.gif")
    print("Saved: cam_animation.gif")
    
    print("\nTo display plots interactively, uncomment plt.show() at end of script")
    # plt.show()
    
    print("\n" + "="*40)
    print("USAGE EXAMPLES")
    print("="*40)
    print("""
# Create a custom cam:
from cam_designer import CamDesigner, CamGeometry, MotionSegment, MotionType

geometry = CamGeometry(
    base_radius=50,      # mm
    roller_radius=10,    # mm
    eccentricity=0       # radial follower
)

segments = [
    MotionSegment(MotionType.CYCLOIDAL, 90, 25),   # Rise 25mm over 90°
    MotionSegment(MotionType.DWELL, 90, 0),        # Dwell
    MotionSegment(MotionType.CYCLOIDAL, 90, -25),  # Fall 25mm over 90°
    MotionSegment(MotionType.DWELL, 90, 0),        # Dwell
]

cam = CamDesigner(geometry, segments)
cam.print_design_summary()

# Get profile coordinates
cam_x, cam_y, pitch_x, pitch_y = cam.get_profile()

# Get motion data
theta, s, v, a, j = cam.get_motion_data()

# Create animation
anim = cam.animate(save_file="my_cam.gif")
    """)