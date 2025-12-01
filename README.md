# Structure from Motion (SfM) Project - Computer Vision 3D Reconstruction

## Project Overview
This project implements a complete Structure from Motion (SfM) pipeline for 3D scene reconstruction from 2D image sequences. The system processes images, extracts features, estimates camera poses, and reconstructs 3D point clouds.

## Project Structure

### Main Components:
1. **Image Loading & Preprocessing** (`load_images_from_folder`, `load_and_sort_images`)
2. **Feature Extraction & Matching** (`feature_matching_pair`, `get_feature_matches_with_keypoints`)
3. **Camera Calibration & Pose Estimation** (`get_camera_intrinsics`, `estimate_essential_matrix`)
4. **3D Reconstruction Pipeline** (`two_view_reconstruction_pipeline`, `FixedSfM` class)
5. **Visualization & Export** (`visualize_3d_points`, `save_point_cloud_ply`)
6. **Outlier Removal & Optimization** (`remove_outliers_and_scale`, `simple_effective_outlier_removal`)

---

## Key Logical Functions Explained

### 1. Image Management Functions

#### `natural_sort_key(path)`
**Purpose:** Natural string sorting (handles numbers in filenames correctly)
```python
# Example: "img10.jpg" comes after "img2.jpg"
Input: "frame_10.jpg" → Output: ['frame_', 10, '.jpg']
```

#### `load_images_from_folder(folder_path, max_images=None)`
**Purpose:** Load images with proper sorting and format handling
- **Input:** Folder path containing images
- **Output:** List of RGB images and corresponding file paths
- **Key Features:** Handles multiple image formats, natural sorting, BGR to RGB conversion

#### `load_and_sort_images(folder_path)`
**Purpose:** Specialized loading that sorts images based on numerical sequences in filenames
- **Logic:** Extracts numbers from filenames for proper temporal ordering
- **Use Case:** Critical for sequential image processing in SfM

#### `display_image_grid(images, image_paths=None, figsize=(20, 10))`
**Purpose:** Visualize multiple images in a grid layout
- **Features:** Displays actual filenames, handles variable grid sizes

---

### 2. Feature Detection & Matching

#### `feature_matching_pair(img1, img2, top_matches=100, ratio_threshold=0.7)`
**Purpose:** Match features between two images using SIFT and ratio test
- **Algorithm:** SIFT keypoint detection + BFMatcher with Lowe's ratio test
- **Output:** Visualization image showing matched features and count of good matches
- **Key Parameter:** `ratio_threshold=0.7` filters ambiguous matches

#### `get_feature_matches_with_keypoints(img1, img2, ratio_threshold=0.75)`
**Purpose:** Advanced feature matching that returns keypoints and coordinates
- **Output:** Point correspondences, keypoints, descriptors, and good matches
- **Use:** Foundation for essential matrix estimation

#### `process_feature_matching(images, image_paths, num_consecutive_pairs=5)`
**Purpose:** Process multiple consecutive image pairs for feature matching
- **Workflow:** Processes N consecutive pairs, displays results in grid
- **Validation:** Checks for sufficient matches and handles failures gracefully

---

### 3. Camera Geometry & Pose Estimation

#### `get_camera_intrinsics(image_width, image_height)`
**Purpose:** Estimate camera intrinsic parameters (focal length, principal point)
- **Assumption:** Simple pinhole camera model
- **Calculation:** 
  - `fx = fy = image_width` (focal length proportional to image width)
  - `cx = image_width / 2`, `cy = image_height / 2` (center of image)
- **Output:** 3×3 intrinsic matrix K

#### `estimate_essential_matrix(pts1, pts2, K)`
**Purpose:** Compute essential matrix from point correspondences
- **Algorithm:** RANSAC-based robust estimation
- **Input:** Point correspondences (pts1 ↔ pts2) and camera matrix K
- **Output:** Essential matrix E and inlier mask
- **Key Parameters:** RANSAC with 99.9% confidence, 1.0 pixel threshold

#### `recover_camera_pose(E, pts1, pts2, K, mask)`
**Purpose:** Extract relative camera rotation and translation
- **Algorithm:** SVD decomposition of essential matrix
- **Output:** Rotation matrix R (3×3), translation vector t (3×1)
- **Checks:** Number of points in front of both cameras

---

### 4. 3D Reconstruction Core Functions

#### `triangulate_points(pts1, pts2, K, R, t, mask)`
**Purpose:** Convert 2D correspondences to 3D points via triangulation
- **Method:** Linear triangulation using projection matrices
- **Projection Matrices:**
  - P1 = K[I|0] (first camera at origin)
  - P2 = K[R|t] (second camera)
- **Output:** 3D point cloud in homogeneous coordinates

#### `filter_points_by_depth(points_3d, R, t, max_depth=100)`
**Purpose:** Remove invalid 3D points using cheirality check
- **Logic:** Points must have positive depth in both camera coordinate systems
- **Filters:** Points behind cameras or beyond reasonable distance
- **Output:** Valid 3D points and boolean mask

#### `two_view_reconstruction_pipeline(img1, img2, output_ply)`
**Purpose:** Complete reconstruction pipeline for two images
- **7-Step Workflow:**
  1. Feature detection and matching
  2. Camera intrinsic matrix creation
  3. Essential matrix estimation
  4. Camera pose recovery
  5. 3D point triangulation
  6. Cheirality check filtering
  7. Visualization and export
- **Output:** 3D point cloud saved as PLY file

---

### 5. Fixed Structure from Motion (FixedSfM Class)

#### Class: `FixedSfM`
**Purpose:** Multi-view reconstruction system for image sequences

**Key Methods:**

1. **`__init__(self, K)`**: Initialize with camera intrinsics
2. **`initialize_first_two_views(img1, img2)`**: 
   - Bootstrap reconstruction using first two images
   - Estimates initial camera poses and 3D points

3. **`register_new_camera(img, img_idx)`**:
   - Registers new image to existing reconstruction
   - Uses PnP (Perspective-n-Point) to estimate new camera pose
   - **Algorithm:** RANSAC-based solvePnP with 12px reprojection error

4. **`triangulate_new_points(img_idx)`**:
   - Creates new 3D points from newly registered camera
   - Triangulates points between new camera and recent existing cameras

5. **`find_2d_3d_correspondences(new_kp, new_desc, new_img_idx)`**:
   - Finds matches between new image and existing reconstruction
   - Critical for camera registration

**Data Structures:**
- `self.cameras`: List of camera poses (R, t) for registered images
- `self.points_3d`: List of reconstructed 3D points
- `self.point_observations`: Tracking which points are visible in which images
- `self.registered_image_indices`: Which images have been successfully registered

---

### 6. Visualization & Export Functions

#### `visualize_3d_points(points_3d, title="3D Point Cloud")`
**Purpose:** Interactive 3D visualization of point cloud
- **Features:** Color-coded by depth, automatic axis scaling, multiple viewpoints

#### `save_point_cloud_ply(points_3d, filename="reconstruction.ply", colors=None)`
**Purpose:** Export 3D points to PLY format
- **Format:** ASCII PLY with XYZ coordinates and RGB colors
- **Compatibility:** Viewable in MeshLab, CloudCompare, etc.

#### `visualize_proper_scaling(points_3d, title="Properly Scaled Reconstruction")`
**Purpose:** Comprehensive visualization with multiple views
- **Includes:** 3D view, top view (X-Y), front view (X-Z), side view (Y-Z)
- **Statistics:** Shows point ranges and bounding box volume

#### `visualize_2d_projections(points_3d)`
**Purpose:** 2D scatter plots of 3D point projections
- **Views:** XY, XZ, and YZ planes for depth analysis

---

### 7. Data Cleaning & Optimization

#### `remove_outliers_and_scale(points_3d, percentile=95)`
**Purpose:** Remove distant outliers from point cloud
- **Method:** Distance-based filtering from centroid
- **Logic:** Keeps points within 95th percentile of distances

#### `simple_effective_outlier_removal(points_3d, method='percentile_95')`
**Purpose:** Multiple outlier removal strategies
- **Methods Available:**
  - `percentile_95/90`: Distance-based percentile filtering
  - `dbscan`: Density-based clustering (removes isolated points)
  - `zscore`: Statistical outlier removal (3σ threshold)
- **Output:** Cleaned point cloud with best method automatically selected

---

## Workflow Pipeline

### 1. Two-View Reconstruction (Basic)
```
Image Loading → Feature Matching → Camera Calibration → 
Essential Matrix → Pose Recovery → Triangulation → Visualization
```

### 2. Multi-View Reconstruction (FixedSfM)
```
Initialize (2 views) → For each additional image:
  1. Find 2D-3D correspondences
  2. Register camera (PnP)
  3. Triangulate new points
  4. Visualize intermediate results
```

### 3. Post-processing
```
Reconstruction → Outlier Removal → Scaling → 
Multi-view Visualization → Export (PLY format)
```

---

## Key Parameters & Tuning

### Feature Matching:
- `ratio_threshold=0.75`: Lowe's ratio test threshold
- `top_matches=100`: Limit matches for visualization

### Geometry Estimation:
- `RANSAC_prob=0.999`: Confidence for essential matrix estimation
- `reprojectionError=12.0`: Pixel threshold for PnP
- `max_depth=100`: Maximum reasonable depth in units

### Outlier Removal:
- `percentile=95`: Default distance percentile for filtering
- DBSCAN: `eps=0.5`, `min_samples=10` for clustering

---

## Dependencies

```python
Required Libraries:
- OpenCV (cv2) >= 4.5.0
- NumPy >= 1.19.0
- Matplotlib >= 3.3.0
- scikit-learn >= 0.24.0 (for DBSCAN)
- SciPy >= 1.6.0 (for statistical functions)
```

## Usage Example

```python
# Basic two-view reconstruction
img1, img2 = load_images_from_folder(FOLDER_PATH, max_images=2)
points_3d, R, t, K = two_view_reconstruction_pipeline(img1, img2)

# Multi-view reconstruction
sfm = FixedSfM(K)
sfm.initialize_first_two_views(images[0], images[1])
for i in range(2, len(images)):
    sfm.register_new_camera(images[i], i)
    sfm.triangulate_new_points(i)

# Export and visualize
final_points = sfm.get_reconstruction()
save_point_cloud_ply(final_points, "final_reconstruction.ply")
visualize_3d_points(final_points)
```

