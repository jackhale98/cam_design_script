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
    MotionSegment(MotionType.POLYNOMIAL_345, 90, -25),  # Fall 25mm over 90°
    MotionSegment(MotionType.DWELL, 90, 0),        # Dwell
]

cam = CamDesigner(geometry, segments)
cam.print_design_summary()

# Get profile coordinates
cam_x, cam_y, pitch_x, pitch_y = cam.get_profile()

# Get motion data
theta, s, v, a, j = cam.get_motion_data()

# Print summary
cam.print_design_summary()
    
# Export coordinates
cam.export_coordinates("cam_coordinates.csv")
cam.export_coordinates("cam_profile.txt", format='solidworks')
    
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