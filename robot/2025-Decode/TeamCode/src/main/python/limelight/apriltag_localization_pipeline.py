import cv2
import numpy as np
import math
from apriltag import apriltag

TAG_FIELD_POSES = {
    # blue tag
    20: (1.413, -1.482, 0.749, math.radians(-54.0)),
    # red tag
    24: (-1.413, -1.482, 0.749, math. radians(54.0)),
}

# Camera intrinsic parameters - YOU MUST CALIBRATE THESE FOR YOUR LIMELIGHT
# These are example values for a typical Limelight camera
# See:  https://docs.limelightvision.io/en/latest/cs_estimating_distance.html
CAMERA_PARAMS = {
    'fx': 960.0,  # Focal length x in pixels (example for 960x720 resolution)
    'fy': 960.0,  # Focal length y in pixels
    'cx': 480.0,  # Principal point x (half of image width)
    'cy': 360.0,  # Principal point y (half of image height)
}

# Camera matrix
camera_matrix = np.array([
    [CAMERA_PARAMS['fx'], 0, CAMERA_PARAMS['cx']],
    [0, CAMERA_PARAMS['fy'], CAMERA_PARAMS['cy']],
    [0, 0, 1]
], dtype=np.float64)

# Distortion coefficients (assume no distortion, or calibrate your camera)
dist_coeffs = np.zeros((4, 1), dtype=np.float64)

TAG_SIZE = 0.1524  # Physical tag size in meters (6 inches, adjust as needed)

detector = apriltag("tag36h11")

def estimate_pose_from_corners(corners, tag_size, camera_matrix, dist_coeffs):
    """
    Estimate 3D pose from AprilTag corners using OpenCV's solvePnP
    
    Args:
        corners: 4x2 numpy array of corner points [lb, rb, rt, lt]
        tag_size: Physical size of the tag in meters
        camera_matrix: 3x3 camera intrinsic matrix
        dist_coeffs:  Distortion coefficients
    
    Returns:
        dict with 'x', 'y', 'z' (position in meters), 'distance', 'rvec', 'tvec', 'success'
    """
    # Define 3D coordinates of tag corners in tag's coordinate system
    # Order: left-bottom, right-bottom, right-top, left-top
    half_size = tag_size / 2.0
    object_points = np.array([
        [-half_size, -half_size, 0],  # left-bottom
        [ half_size, -half_size, 0],  # right-bottom
        [ half_size,  half_size, 0],  # right-top
        [-half_size,  half_size, 0],  # left-top
    ], dtype=np.float64)
    
    # Image points from detection (convert to proper format)
    image_points = corners.astype(np.float64)
    
    # Solve PnP to get rotation and translation vectors
    success, rvec, tvec = cv2.solvePnP(
        object_points,
        image_points,
        camera_matrix,
        dist_coeffs,
        flags=cv2.SOLVEPNP_IPPE_SQUARE  # Use IPPE for planar objects (best for AprilTags)
    )
    
    if not success: 
        return {'success': False}
    
    # Extract translation (position of tag in camera frame)
    x, y, z = tvec. flatten()
    distance = np.sqrt(x**2 + y**2 + z**2)
    
    # Convert rotation vector to rotation matrix
    rmat, _ = cv2.Rodrigues(rvec)
    
    return {
        'x': x,
        'y': y,
        'z': z,
        'distance': distance,
        'rvec': rvec,
        'tvec': tvec,
        'rmat': rmat,
        'success': True
    }

def transform_to_field_coordinates(camera_pose, tag_id, tag_field_poses):
    """
    Transform camera pose to field coordinates using known tag positions
    
    Args:
        camera_pose: Dict with 'x', 'y', 'z', 'rmat' in camera frame
        tag_id: ID of detected tag
        tag_field_poses: Dictionary of tag positions on field
    
    Returns: 
        tuple: (field_x, field_y, field_z) or None
    """
    if tag_id not in tag_field_poses or not camera_pose['success']:
        return None
    
    # Get tag's known field position
    field_x, field_y, field_z, field_yaw = tag_field_poses[tag_id]
    
    # Camera position relative to tag (negate because tvec is tag position in camera frame)
    # We need camera position in tag frame
    tag_to_camera = -camera_pose['rmat']. T @ camera_pose['tvec']. flatten()
    
    # Rotation matrix for tag orientation on field (rotation around Z axis)
    cos_yaw = np.cos(field_yaw)
    sin_yaw = np.sin(field_yaw)
    field_rotation = np.array([
        [cos_yaw, -sin_yaw, 0],
        [sin_yaw, cos_yaw, 0],
        [0, 0, 1]
    ], dtype=np.float64)
    
    # Transform camera position to field coordinates
    camera_in_field = field_rotation @ tag_to_camera + np.array([field_x, field_y, field_z])
    
    return tuple(camera_in_field)

def drawDecorations(image, pose_info=""):
    cv2.putText(image,
                'Limelight python script! ',
                (0, 230),
                cv2.FONT_HERSHEY_SIMPLEX,
                .5, (0, 255, 0), 1, cv2.LINE_AA)
    
    # Display pose information
    if pose_info: 
        y_offset = 250
        for line in pose_info.split('\n'):
            if line.strip():  # Only draw non-empty lines
                cv2.putText(image, line, (0, y_offset),
                           cv2.FONT_HERSHEY_SIMPLEX,
                           .4, (0, 255, 0), 1, cv2.LINE_AA)
                y_offset += 15

def draw_axis(image, camera_matrix, dist_coeffs, rvec, tvec, length=0.1):
    """
    Draw 3D axes on the tag for visualization
    """
    # Define axis points
    axis_points = np. float32([
        [0, 0, 0],           # Origin
        [length, 0, 0],      # X axis (red)
        [0, length, 0],      # Y axis (green)
        [0, 0, -length]      # Z axis (blue) - negative because Z points into tag
    ])
    
    # Project 3D points to image plane
    img_points, _ = cv2.projectPoints(axis_points, rvec, tvec, camera_matrix, dist_coeffs)
    img_points = img_points.reshape(-1, 2).astype(int)
    
    # Draw axes
    origin = tuple(img_points[0])
    cv2.line(image, origin, tuple(img_points[1]), (0, 0, 255), 3)  # X - Red
    cv2.line(image, origin, tuple(img_points[2]), (0, 255, 0), 3)  # Y - Green
    cv2.line(image, origin, tuple(img_points[3]), (255, 0, 0), 3)  # Z - Blue

# runPipeline() is called every frame by Limelight's backend. 
def runPipeline(image, llrobot):
    img_gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    detections = detector.detect(img_gray)
    
    largestContour = np.array([[]])
    llpython = [0, 0, 0, 0, 0, 0, 0, 0]
    pose_info = ""
    
    # Process detections
    for detection in detections:
        tag_id = detection['id']
        
        # Get corners (left-bottom, right-bottom, right-top, left-top)
        corners = np.array(detection['lb-rb-rt-lt'], dtype=np.float64)
        
        # Draw bounding boxes
        for i in range(4):
            start_point = tuple(corners[i]. astype(int))
            end_point = tuple(corners[(i+1) % 4].astype(int))
            cv2.line(image, start_point, end_point, (0, 255, 0), 2)
        
        # Draw tag ID
        center = detection['center']
        cv2.putText(image, f"ID: {tag_id}", 
                   (int(center[0]) - 20, int(center[1]) - 10),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        
        # Estimate 3D pose
        pose_3d = estimate_pose_from_corners(corners, TAG_SIZE, camera_matrix, dist_coeffs)
        
        if pose_3d['success']:
            # Position relative to camera
            x, y, z = pose_3d['x'], pose_3d['y'], pose_3d['z']
            distance = pose_3d['distance']
            
            # Draw 3D axes on the tag
            draw_axis(image, camera_matrix, dist_coeffs, pose_3d['rvec'], pose_3d['tvec'], TAG_SIZE * 0.5)
            
            pose_info += f"Tag {tag_id}:  Cam({x:.3f}, {y:.3f}, {z:.3f})m, D={distance:.3f}m\n"
            
            # Transform to field coordinates if this is a known tag
            if tag_id in TAG_FIELD_POSES: 
                field_pos = transform_to_field_coordinates(pose_3d, tag_id, TAG_FIELD_POSES)
                if field_pos is not None:
                    pose_info += f"Field: ({field_pos[0]:.3f}, {field_pos[1]:.3f}, {field_pos[2]:.3f})m\n"
                    
                    # Store in llpython array (first valid detection only)
                    if llpython[0] == 0:
                        llpython[0] = tag_id
                        llpython[1] = x  # Camera-relative X
                        llpython[2] = y  # Camera-relative Y
                        llpython[3] = z  # Camera-relative Z
                        llpython[4] = field_pos[0]  # Field X
                        llpython[5] = field_pos[1]  # Field Y
                        llpython[6] = field_pos[2]  # Field Z
                        llpython[7] = distance
    
    drawDecorations(image, pose_info)
    
    return largestContour, image, llpython