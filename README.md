# Cam Profile Designer

A Python tool for designing cam mechanisms from desired follower motion specifications. Define the motion you want, and the tool outputs the cam profile coordinates, motion diagrams, design validation, and animations.

![Cam Profile Example](cam_profile.png)

![Motion Diagrams](motion_diagrams.png)

![Cam Animation](cam_animation.gif)

## Features

- **Motion-first design**: Specify desired follower motion, get the required cam profile
- **Multiple motion laws**: Cycloidal, modified trapezoidal, modified sine, polynomial, and more
- **Design validation**: Automatic checking of pressure angle and radius of curvature constraints
- **Multiple export formats**: CSV, SolidWorks XYZ curves, DXF for CAD import
- **Visualization**: SVAJ diagrams, profile plots, pressure angle plots
- **Animation**: Verify your design with animated cam-follower simulation
- **Pure Python**: Only requires NumPy and Matplotlib

## Installation

### Requirements

- Python 3.7 or higher
- NumPy
- Matplotlib

### Optional Dependencies

- `ezdxf` — For DXF export (CAD interchange format)
- `pillow` — For saving animations as GIF

### Install

```bash
# Clone or download cam_designer.py to your project folder

# Install required packages
pip install numpy matplotlib

# Optional: for DXF export and GIF animations
pip install ezdxf pillow
```

## Quick Start

```python
from cam_designer import CamDesigner, CamGeometry, MotionSegment, MotionType

# 1. Define cam geometry
geometry = CamGeometry(
    base_radius=50,      # Base circle radius (mm)
    roller_radius=10,    # Follower roller radius (mm)
    eccentricity=0       # Follower offset from center (0 = radial)
)

# 2. Define desired motion (must sum to 360°)
segments = [
    MotionSegment(MotionType.CYCLOIDAL, 90, 25),   # Rise 25mm over 90°
    MotionSegment(MotionType.DWELL, 90, 0),        # Dwell at top for 90°
    MotionSegment(MotionType.CYCLOIDAL, 90, -25),  # Fall 25mm over 90°
    MotionSegment(MotionType.DWELL, 90, 0),        # Dwell at bottom for 90°
]

# 3. Create the cam
cam = CamDesigner(geometry, segments)

# 4. View results
cam.print_design_summary()
cam.plot_motion()
cam.plot_profile()
cam.animate(save_file="my_cam.gif")

# 5. Export for manufacturing
cam.export_coordinates('cam_profile.txt', format='solidworks')
```

## Cam Design Fundamentals

### Terminology

| Term | Definition |
|------|------------|
| **Base Circle** | Smallest radius of the physical cam surface |
| **Prime Circle** | Base circle + roller radius; minimum radius of roller center path |
| **Pitch Curve** | Path traced by the roller center as the cam rotates |
| **Cam Surface** | The actual cam profile (what you manufacture) |
| **Pressure Angle** | Angle between follower motion direction and the contact normal |
| **Lift/Rise** | Total follower displacement |
| **Dwell** | Period where follower remains stationary |

### Design Workflow

```
┌─────────────────────────────────────────────────────────────────┐
│  1. SPECIFY MOTION         What motion does your follower need? │
│     ├── Rise segments      (positive displacement)              │
│     ├── Fall segments      (negative displacement)              │
│     └── Dwell segments     (zero displacement)                  │
├─────────────────────────────────────────────────────────────────┤
│  2. CHOOSE MOTION LAWS     How should each segment move?        │
│     └── Cycloidal, polynomial, harmonic, etc.                   │
├─────────────────────────────────────────────────────────────────┤
│  3. SET GEOMETRY           Physical constraints                 │
│     ├── Base radius        (affects pressure angle)             │
│     ├── Roller radius      (affects minimum cam size)           │
│     └── Eccentricity       (follower offset)                    │
├─────────────────────────────────────────────────────────────────┤
│  4. VALIDATE DESIGN        Check constraints                    │
│     ├── Pressure angle     (should be < 30°)                    │
│     └── Radius of curvature (must be > roller radius)           │
├─────────────────────────────────────────────────────────────────┤
│  5. EXPORT & MANUFACTURE   Get coordinates for CAD/CAM          │
└─────────────────────────────────────────────────────────────────┘
```

## Motion Laws

Choose the appropriate motion law based on your application:

### Recommended for Most Applications

| Motion Law | Description | Best For |
|------------|-------------|----------|
| `CYCLOIDAL` | Zero velocity & acceleration at endpoints | High-speed cams, general purpose |
| `MODIFIED_TRAPEZOIDAL` | Balanced peak velocity and acceleration | Industrial machinery |
| `MODIFIED_SINE` | Lower peak acceleration than cycloidal | High-speed, lower vibration |
| `POLYNOMIAL_345` | 3-4-5 polynomial, smooth motion | General purpose |
| `POLYNOMIAL_4567` | 4-5-6-7 polynomial, zero jerk at endpoints | Very high-speed, precision |

### Use with Caution

| Motion Law | Description | Limitation |
|------------|-------------|------------|
| `SIMPLE_HARMONIC` | Sinusoidal motion | Discontinuous acceleration — causes vibration |
| `CONSTANT_VELOCITY` | Linear motion | Infinite acceleration at endpoints — **low speed only** |
| `DWELL` | No motion | Use between rise/fall segments |

### Motion Law Comparison

```
                    Peak Values (normalized to cycloidal = 1.0)
                    ┌────────────────────────────────────────────┐
Motion Law          │  Velocity  │  Acceleration  │    Jerk     │
────────────────────┼────────────┼────────────────┼─────────────┤
Cycloidal           │    1.00    │     1.00       │    1.00     │
Modified Trapezoid  │    1.12    │     0.69       │    0.69     │
Modified Sine       │    1.00    │     0.87       │    1.10     │
Polynomial 3-4-5    │    0.94    │     0.93       │    1.41     │
Polynomial 4-5-6-7  │    1.09    │     1.07       │    1.46     │
Simple Harmonic     │    0.79    │     0.79       │     ∞*      │
                    └────────────────────────────────────────────┘
                    * Discontinuous at segment boundaries
```

## API Reference

### CamGeometry

```python
CamGeometry(
    base_radius: float,      # Base circle radius (mm)
    roller_radius: float,    # Roller follower radius (mm), 0 for flat-faced
    eccentricity: float = 0  # Follower offset from cam center (mm)
)
```

### MotionSegment

```python
MotionSegment(
    motion_type: MotionType,  # Type of motion law
    duration_deg: float,      # Angular duration in degrees
    displacement: float       # Total displacement (+rise, -fall, 0=dwell)
)
```

### CamDesigner

```python
cam = CamDesigner(
    geometry: CamGeometry,        # Cam physical geometry
    segments: List[MotionSegment], # Motion profile segments (must sum to 360°)
    resolution: int = 360          # Points per rotation (default: 1° increments)
)

# Methods
cam.print_design_summary()                    # Print design report
cam.get_profile()                             # Returns: cam_x, cam_y, pitch_x, pitch_y
cam.get_motion_data()                         # Returns: theta_deg, s, v, a, j
cam.export_coordinates(filename, format)      # Export to file
cam.plot_motion()                             # SVAJ diagrams
cam.plot_profile()                            # Cam profile plot
cam.plot_pressure_angle()                     # Pressure angle plot
cam.animate(interval=50, save_file=None)      # Animated visualization
```

### Export Formats

```python
# CSV with all data
cam.export_coordinates('cam.csv', format='csv')

# SolidWorks XYZ curve file
cam.export_coordinates('cam.txt', format='solidworks')

# DXF for CAD programs
cam.export_coordinates('cam.dxf', format='dxf')

# Human-readable text
cam.export_coordinates('cam.txt', format='txt')
```

## Design Guidelines

### Pressure Angle

The pressure angle affects force transmission efficiency. Keep it under 30° for translating followers.

**If pressure angle is too high:**
- Increase base circle radius
- Reduce lift amount
- Increase rise/fall duration (degrees)

```python
# Example: Increasing base radius to reduce pressure angle
geometry = CamGeometry(base_radius=75, roller_radius=10)  # Was 50, now 75
```

### Radius of Curvature

The minimum radius of curvature must exceed the roller radius to avoid undercutting.

**If radius of curvature is too small:**
- Increase base circle radius
- Use a smaller roller
- Choose a different motion law

### Resolution

Default resolution is 360 points (1° increments). Increase for:
- High-precision manufacturing: `resolution=720` or `1440`
- CNC machining: `resolution=720` minimum
- Smooth animations: `resolution=360` is usually sufficient

```python
cam = CamDesigner(geometry, segments, resolution=720)  # 0.5° increments
```

## Examples

### Double-Dwell Cam (Rise-Dwell-Fall-Dwell)

Classic industrial cam for pick-and-place operations.

```python
geometry = CamGeometry(base_radius=50, roller_radius=10)

segments = [
    MotionSegment(MotionType.CYCLOIDAL, 90, 25),   # Rise
    MotionSegment(MotionType.DWELL, 90, 0),        # Dwell at top
    MotionSegment(MotionType.CYCLOIDAL, 90, -25),  # Fall
    MotionSegment(MotionType.DWELL, 90, 0),        # Dwell at bottom
]

cam = CamDesigner(geometry, segments)
```

### Single-Dwell Cam (Rise-Fall-Dwell)

Used when only one dwell period is needed.

```python
segments = [
    MotionSegment(MotionType.MODIFIED_SINE, 120, 20),   # Rise
    MotionSegment(MotionType.MODIFIED_SINE, 120, -20),  # Fall
    MotionSegment(MotionType.DWELL, 120, 0),            # Dwell
]
```

### Asymmetric Cam (Quick Rise, Slow Fall)

When you need different speeds for rise and fall.

```python
segments = [
    MotionSegment(MotionType.POLYNOMIAL_4567, 60, 30),   # Quick rise (60°)
    MotionSegment(MotionType.DWELL, 60, 0),              # Dwell
    MotionSegment(MotionType.CYCLOIDAL, 180, -30),       # Slow fall (180°)
    MotionSegment(MotionType.DWELL, 60, 0),              # Dwell
]
```

### Multi-Rise Cam

Complex motion with multiple rises and falls.

```python
segments = [
    MotionSegment(MotionType.CYCLOIDAL, 60, 15),    # First rise
    MotionSegment(MotionType.DWELL, 30, 0),         # Short dwell
    MotionSegment(MotionType.CYCLOIDAL, 60, 10),    # Second rise
    MotionSegment(MotionType.DWELL, 30, 0),         # Dwell at top
    MotionSegment(MotionType.CYCLOIDAL, 120, -25),  # Full fall
    MotionSegment(MotionType.DWELL, 60, 0),         # Dwell at bottom
]
```

## Importing into CAD Software

### SolidWorks

1. Export: `cam.export_coordinates('cam.txt', format='solidworks')`
2. In SolidWorks: **Insert → Curve → Curve Through XYZ Points**
3. Browse to file and import
4. Create sketch, use **Convert Entities** to add curve to sketch
5. Extrude to desired thickness

See `SOLIDWORKS_IMPORT_GUIDE.md` for detailed instructions.

### Other CAD Software (AutoCAD, Fusion 360, etc.)

Use DXF export:
```python
cam.export_coordinates('cam.dxf', format='dxf')
```

Most CAD software can open DXF files directly.

## Output Files

| File | Description |
|------|-------------|
| `cam_coordinates.csv` | Full data: angles, coordinates, displacement, pressure angle |
| `cam_profile.txt` | SolidWorks XYZ curve format |
| `cam_profile.dxf` | DXF with cam surface, pitch curve, and base circle |
| `motion_diagrams.png` | SVAJ plots (displacement, velocity, acceleration, jerk) |
| `cam_profile.png` | Visual of cam shape |
| `pressure_angle.png` | Pressure angle vs cam angle |
| `cam_animation.gif` | Animated mechanism visualization |

## Troubleshooting

### "Segment durations must sum to 360°"

Your motion segments don't add up to a full rotation. Check your `duration_deg` values.

```python
# Wrong - sums to 300°
segments = [
    MotionSegment(MotionType.CYCLOIDAL, 90, 25),
    MotionSegment(MotionType.DWELL, 90, 0),
    MotionSegment(MotionType.CYCLOIDAL, 90, -25),
    # Missing segment!
]

# Correct - sums to 360°
segments = [
    MotionSegment(MotionType.CYCLOIDAL, 90, 25),
    MotionSegment(MotionType.DWELL, 90, 0),
    MotionSegment(MotionType.CYCLOIDAL, 90, -25),
    MotionSegment(MotionType.DWELL, 90, 0),  # Added
]
```

### "Pressure angle exceeds 30° limit"

Your cam is too aggressive. Solutions:
- Increase `base_radius`
- Reduce displacement (lift)
- Increase duration of rise/fall segments

### "Cam will have undercutting"

The cam surface curves too sharply. Solutions:
- Increase `base_radius`
- Use smaller `roller_radius`
- Try a different motion law

### Import error with folder name

If your folder is named `cam_designer`, Python gets confused. Rename the folder or use:
```python
from cam_designer.cam_designer import CamDesigner, ...
```

### Animation not saving

Ensure `pillow` is installed:
```bash
pip install pillow
```

## Theory and References

### Recommended Textbooks

1. **Norton, R.L. "Cam Design and Manufacturing Handbook"** (Industrial Press)
   - The definitive reference for cam design
   - Available on Internet Archive: https://archive.org/details/camdesignmanufac0000nort

2. **Chen, F.Y. "Mechanics and Design of Cam Mechanisms"** (Pergamon)
   - Excellent mathematical treatment
   - Available on Internet Archive: https://archive.org/details/mechanicsdesigno0000chen

3. **Erdman & Sandor "Mechanism Design: Analysis and Synthesis"** (Pearson)
   - Chapter 6 covers cam design
   - Good balance of theory and practice

### Free Online Resources

- [MIT OpenCourseWare - Machine Design](https://ocw.mit.edu/courses/mechanical-engineering/)
- [Introduction to Mechanism Design (PDF)](https://btu.edu.eg/wp-content/uploads/2020/03/Introduction-to-mechanism-design_-with-computer-applications-PDFDrive.com-.pdf)

### Key Equations

**Pressure Angle (radial follower):**
```
φ = arctan(ds/dθ / (Rb + Rr + s))
```

**Pitch Curve Radius:**
```
Rp = Rb + Rr + s(θ)
```

**Cam Surface:** Pitch curve offset inward by roller radius along the curve normal.

## License

This code is provided for educational purposes. Use freely in your projects.

## Contributing

Suggestions and improvements welcome! Key areas for enhancement:
- Offset follower support (partially implemented)
- Flat-faced follower support
- Oscillating follower support  
- Conjugate cam generation
- Force/torque analysis
- Spring sizing calculations

---

*Generated for educational purposes. Always validate designs with professional engineering analysis before manufacturing.*