#!/usr/bin/env python3

"""
UE5 Batch Capture Script for Cable Detection Dataset Generation

This script automates the capture of synthetic data from UNav-Sim/UE5
for training cable detection models.
"""

import airsim
import numpy as np
import cv2
import os
import json
import time
import argparse
from pathlib import Path
import yaml
from datetime import datetime

class UE5BatchCapture:
    def __init__(self, config_path='config/synthetic_data.yaml'):
        """Initialize the batch capture system"""
        self.config = self.load_config(config_path)
        self.client = None
        self.output_dir = Path(self.config['output']['base_dir'])
        self.current_session = None
        
        # Create output directories
        self.setup_output_directories()
        
        # Connect to AirSim
        self.connect_airsim()
        
    def load_config(self, config_path):
        """Load configuration from YAML file"""
        default_config = {
            'airsim': {
                'vehicle_name': 'BlueROV2',
                'camera_name': 'front_center',
                'segmentation_camera': 'front_center_seg'
            },
            'capture': {
                'num_samples': 1000,
                'image_size': [640, 640],
                'depth_range': [1, 50],
                'altitude_range': [1, 10]
            },
            'randomization': {
                'lighting': {
                    'intensity_range': [0.1, 2.0],
                    'color_temperature_range': [3000, 8000]
                },
                'water': {
                    'turbidity_range': [0.1, 5.0],
                    'visibility_range': [5, 50]
                },
                'seafloor': {
                    'materials': ['sand', 'rock', 'silt', 'coral'],
                    'texture_scale_range': [0.5, 2.0]
                },
                'cable': {
                    'materials': ['black', 'gray', 'brown'],
                    'diameters': [0.1, 0.15, 0.2, 0.25],  # meters
                    'burial_depths': [0.0, 0.05, 0.1, 0.15]  # meters (0 = surface)
                }
            },
            'output': {
                'base_dir': 'data/synthetic',
                'formats': ['coco', 'yolo'],
                'save_depth': True,
                'save_segmentation': True
            }
        }
        
        if os.path.exists(config_path):
            with open(config_path, 'r') as f:
                user_config = yaml.safe_load(f)
                # Merge configs
                default_config.update(user_config)
        
        return default_config
    
    def setup_output_directories(self):
        """Create output directory structure"""
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.current_session = f'session_{timestamp}'
        
        session_dir = self.output_dir / self.current_session
        
        # Create directories
        dirs = ['images', 'masks', 'depth', 'annotations', 'metadata']
        for dir_name in dirs:
            (session_dir / dir_name).mkdir(parents=True, exist_ok=True)
        
        self.session_dir = session_dir
        print(f"Output directory: {self.session_dir}")
    
    def connect_airsim(self):
        """Connect to AirSim"""
        try:
            self.client = airsim.MultirotorClient()
            self.client.confirmConnection()
            self.client.enableApiControl(True, self.config['airsim']['vehicle_name'])
            print("Connected to AirSim successfully")
        except Exception as e:
            print(f"Failed to connect to AirSim: {e}")
            raise
    
    def randomize_environment(self, sample_id):
        """Apply domain randomization to the environment"""
        # This would integrate with UE5's material/lighting systems
        # For now, we'll simulate the parameters
        
        randomization = {}
        
        # Lighting randomization
        light_config = self.config['randomization']['lighting']
        randomization['lighting'] = {
            'intensity': np.random.uniform(*light_config['intensity_range']),
            'color_temp': np.random.uniform(*light_config['color_temperature_range'])
        }
        
        # Water properties
        water_config = self.config['randomization']['water']
        randomization['water'] = {
            'turbidity': np.random.uniform(*water_config['turbidity_range']),
            'visibility': np.random.uniform(*water_config['visibility_range'])
        }
        
        # Seafloor
        seafloor_config = self.config['randomization']['seafloor']
        randomization['seafloor'] = {
            'material': np.random.choice(seafloor_config['materials']),
            'texture_scale': np.random.uniform(*seafloor_config['texture_scale_range'])
        }
        
        # Cable properties
        cable_config = self.config['randomization']['cable']
        randomization['cable'] = {
            'material': np.random.choice(cable_config['materials']),
            'diameter': np.random.choice(cable_config['diameters']),
            'burial_depth': np.random.choice(cable_config['burial_depths'])
        }
        
        # TODO: Send these parameters to UE5 via AirSim API
        # For now, we'll just log them
        
        return randomization
    
    def generate_random_pose(self):
        """Generate a random camera pose for data capture"""
        capture_config = self.config['capture']
        
        # Random position
        x = np.random.uniform(-50, 50)
        y = np.random.uniform(-50, 50)
        z = -np.random.uniform(*capture_config['altitude_range'])  # Negative for underwater
        
        # Random orientation (mostly looking down/forward)
        roll = np.random.uniform(-0.2, 0.2)
        pitch = np.random.uniform(-0.5, 0.1)  # Slightly downward
        yaw = np.random.uniform(-np.pi, np.pi)
        
        pose = airsim.Pose()
        pose.position = airsim.Vector3r(x, y, z)
        pose.orientation = airsim.to_quaternion(pitch, roll, yaw)
        
        return pose
    
    def capture_images(self, sample_id, pose):
        """Capture RGB, depth, and segmentation images"""
        try:
            # Move to pose
            self.client.simSetVehiclePose(pose, True, self.config['airsim']['vehicle_name'])
            time.sleep(0.5)  # Allow movement to complete
            
            # Request images
            requests = [
                airsim.ImageRequest(self.config['airsim']['camera_name'], 
                                  airsim.ImageType.Scene, False, False),
                airsim.ImageRequest(self.config['airsim']['camera_name'], 
                                  airsim.ImageType.DepthVis, True, False),
                airsim.ImageRequest(self.config['airsim']['camera_name'], 
                                  airsim.ImageType.Segmentation, False, False)
            ]
            
            responses = self.client.simGetImages(requests, self.config['airsim']['vehicle_name'])
            
            images = {}
            
            # Process RGB image
            if len(responses[0].image_data_uint8) > 0:
                img_rgb = np.frombuffer(responses[0].image_data_uint8, dtype=np.uint8)
                img_rgb = img_rgb.reshape(responses[0].height, responses[0].width, 3)
                img_rgb = cv2.cvtColor(img_rgb, cv2.COLOR_BGR2RGB)
                images['rgb'] = img_rgb
                
                # Save RGB
                rgb_path = self.session_dir / 'images' / f'sample_{sample_id:06d}.jpg'
                cv2.imwrite(str(rgb_path), cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR))
            
            # Process depth image
            if len(responses[1].image_data_float) > 0:
                img_depth = np.array(responses[1].image_data_float, dtype=np.float32)
                img_depth = img_depth.reshape(responses[1].height, responses[1].width)
                images['depth'] = img_depth
                
                if self.config['output']['save_depth']:
                    depth_path = self.session_dir / 'depth' / f'sample_{sample_id:06d}.png'
                    # Normalize depth for saving
                    depth_norm = (img_depth / np.max(img_depth) * 65535).astype(np.uint16)
                    cv2.imwrite(str(depth_path), depth_norm)
            
            # Process segmentation image
            if len(responses[2].image_data_uint8) > 0:
                img_seg = np.frombuffer(responses[2].image_data_uint8, dtype=np.uint8)
                img_seg = img_seg.reshape(responses[2].height, responses[2].width, 3)
                
                # Convert to mask (assuming cable has specific segmentation ID)
                mask = self.extract_cable_mask(img_seg)
                images['mask'] = mask
                
                if self.config['output']['save_segmentation']:
                    mask_path = self.session_dir / 'masks' / f'sample_{sample_id:06d}.png'
                    cv2.imwrite(str(mask_path), mask)
            
            return images
            
        except Exception as e:
            print(f"Error capturing images for sample {sample_id}: {e}")
            return None
    
    def extract_cable_mask(self, segmentation_image):
        """Extract cable mask from segmentation image"""
        # This depends on how cables are marked in the segmentation
        # For this example, assume cables have a specific color/ID
        
        # Convert RGB segmentation to single channel
        # You might need to adjust this based on your segmentation setup
        gray_seg = cv2.cvtColor(segmentation_image, cv2.COLOR_RGB2GRAY)
        
        # Threshold for cable pixels (adjust based on your segmentation IDs)
        # This is a placeholder - you'll need to know the actual cable ID
        cable_mask = (gray_seg == 128).astype(np.uint8) * 255  # Assuming cable ID is 128
        
        return cable_mask
    
    def generate_annotations(self, sample_id, images, randomization_params):
        """Generate annotations in multiple formats"""
        if 'mask' not in images:
            return
        
        mask = images['mask']
        annotations = {}
        
        # Extract cable information from mask
        cable_info = self.extract_cable_info(mask)
        
        if cable_info is None:
            return
        
        # Generate COCO format annotation
        if 'coco' in self.config['output']['formats']:
            coco_annotation = self.generate_coco_annotation(sample_id, cable_info, images['rgb'].shape)
            annotations['coco'] = coco_annotation
        
        # Generate YOLO format annotation
        if 'yolo' in self.config['output']['formats']:
            yolo_annotation = self.generate_yolo_annotation(cable_info, images['rgb'].shape)
            annotations['yolo'] = yolo_annotation
            
            # Save YOLO format
            yolo_path = self.session_dir / 'annotations' / f'sample_{sample_id:06d}.txt'
            with open(yolo_path, 'w') as f:
                f.write(yolo_annotation)
        
        # Save metadata
        metadata = {
            'sample_id': sample_id,
            'randomization': randomization_params,
            'cable_info': cable_info,
            'annotations': annotations
        }
        
        metadata_path = self.session_dir / 'metadata' / f'sample_{sample_id:06d}.json'
        with open(metadata_path, 'w') as f:
            json.dump(metadata, f, indent=2)
    
    def extract_cable_info(self, mask):
        """Extract cable centerline and bounding box from mask"""
        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if not contours:
            return None
        
        # Get largest contour (main cable)
        largest_contour = max(contours, key=cv2.contourArea)
        
        if cv2.contourArea(largest_contour) < 100:  # Minimum area threshold
            return None
        
        # Bounding box
        x, y, w, h = cv2.boundingRect(largest_contour)
        
        # Extract centerline
        centerline = self.extract_centerline(mask)
        
        return {
            'bbox': [x, y, w, h],
            'area': cv2.contourArea(largest_contour),
            'centerline': centerline,
            'contour': largest_contour.tolist()
        }
    
    def extract_centerline(self, mask):
        """Extract centerline from binary mask"""
        # Skeletonization
        kernel = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
        skeleton = np.zeros_like(mask)
        
        while True:
            eroded = cv2.erode(mask, kernel)
            temp = cv2.dilate(eroded, kernel)
            temp = cv2.subtract(mask, temp)
            skeleton = cv2.bitwise_or(skeleton, temp)
            mask_copy = eroded.copy()
            
            if cv2.countNonZero(mask_copy) == 0:
                break
                
            mask = mask_copy
        
        # Extract centerline points
        y_coords, x_coords = np.where(skeleton > 0)
        
        if len(x_coords) == 0:
            return []
        
        # Sort points along the line
        points = list(zip(x_coords, y_coords))
        
        # Simple sorting by x-coordinate (you might want to improve this)
        points.sort(key=lambda p: p[0])
        
        return points
    
    def generate_coco_annotation(self, sample_id, cable_info, image_shape):
        """Generate COCO format annotation"""
        return {
            'id': sample_id,
            'image_id': sample_id,
            'category_id': 1,  # Cable category
            'bbox': cable_info['bbox'],
            'area': cable_info['area'],
            'iscrowd': 0,
            'segmentation': [cable_info['contour']]
        }
    
    def generate_yolo_annotation(self, cable_info, image_shape):
        """Generate YOLO format annotation"""
        h, w = image_shape[:2]
        x, y, box_w, box_h = cable_info['bbox']
        
        # Convert to YOLO format (normalized)
        center_x = (x + box_w / 2) / w
        center_y = (y + box_h / 2) / h
        norm_w = box_w / w
        norm_h = box_h / h
        
        return f"0 {center_x:.6f} {center_y:.6f} {norm_w:.6f} {norm_h:.6f}"
    
    def run_batch_capture(self):
        """Run the main batch capture process"""
        num_samples = self.config['capture']['num_samples']
        
        print(f"Starting batch capture of {num_samples} samples...")
        
        # Create dataset info file
        dataset_info = {
            'name': 'Taiwan Strait Cable Dataset',
            'version': '1.0',
            'description': 'Synthetic underwater cable detection dataset',
            'date_created': datetime.now().isoformat(),
            'session': self.current_session,
            'config': self.config,
            'num_samples': num_samples
        }
        
        info_path = self.session_dir / 'dataset_info.json'
        with open(info_path, 'w') as f:
            json.dump(dataset_info, f, indent=2)
        
        successful_captures = 0
        
        for sample_id in range(num_samples):
            try:
                print(f"Capturing sample {sample_id + 1}/{num_samples}...")
                
                # Apply randomization
                randomization_params = self.randomize_environment(sample_id)
                
                # Generate random pose
                pose = self.generate_random_pose()
                
                # Capture images
                images = self.capture_images(sample_id, pose)
                
                if images is not None:
                    # Generate annotations
                    self.generate_annotations(sample_id, images, randomization_params)
                    successful_captures += 1
                
                # Progress update
                if (sample_id + 1) % 100 == 0:
                    print(f"Progress: {sample_id + 1}/{num_samples} ({successful_captures} successful)")
                
            except Exception as e:
                print(f"Error processing sample {sample_id}: {e}")
                continue
        
        print(f"Batch capture complete! {successful_captures}/{num_samples} samples captured successfully.")
        print(f"Data saved to: {self.session_dir}")

def main():
    parser = argparse.ArgumentParser(description='UE5 Batch Capture for Cable Detection')
    parser.add_argument('--config', type=str, default='config/synthetic_data.yaml',
                       help='Configuration file path')
    parser.add_argument('--samples', type=int, help='Number of samples to capture')
    
    args = parser.parse_args()
    
    try:
        capturer = UE5BatchCapture(args.config)
        
        if args.samples:
            capturer.config['capture']['num_samples'] = args.samples
        
        capturer.run_batch_capture()
        
    except KeyboardInterrupt:
        print("\nCapture interrupted by user")
    except Exception as e:
        print(f"Error: {e}")

if __name__ == '__main__':
    main()