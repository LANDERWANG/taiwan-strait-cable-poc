#!/usr/bin/env python3

"""
Label Tools for Cable Detection Dataset

Utilities for processing and converting annotations between different formats.
"""

import cv2
import numpy as np
import json
import os
import argparse
from pathlib import Path
import yaml
from typing import List, Dict, Tuple
import matplotlib.pyplot as plt

class LabelConverter:
    def __init__(self):
        self.coco_categories = [
            {'id': 1, 'name': 'cable', 'supercategory': 'object'}
        ]
    
    def mask_to_bbox(self, mask: np.ndarray) -> List[int]:
        """Convert binary mask to bounding box [x, y, width, height]"""
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if not contours:
            return [0, 0, 0, 0]
        
        # Get bounding box of largest contour
        largest_contour = max(contours, key=cv2.contourArea)
        x, y, w, h = cv2.boundingRect(largest_contour)
        
        return [x, y, w, h]
    
    def mask_to_polygon(self, mask: np.ndarray) -> List[List[float]]:
        """Convert binary mask to polygon segmentation"""
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if not contours:
            return []
        
        polygons = []
        for contour in contours:
            # Simplify contour
            epsilon = 0.02 * cv2.arcLength(contour, True)
            simplified = cv2.approxPolyDP(contour, epsilon, True)
            
            if len(simplified) >= 3:  # Valid polygon needs at least 3 points
                polygon = simplified.flatten().tolist()
                polygons.append(polygon)
        
        return polygons
    
    def mask_to_centerline(self, mask: np.ndarray) -> List[Tuple[float, float]]:
        """Extract centerline from binary mask using skeletonization"""
        # Ensure mask is binary
        if mask.max() > 1:
            mask = (mask > 127).astype(np.uint8)
        
        # Skeletonization
        skeleton = self.skeletonize(mask)
        
        # Extract centerline points
        y_coords, x_coords = np.where(skeleton > 0)
        
        if len(x_coords) == 0:
            return []
        
        # Sort points to form a continuous line
        points = list(zip(x_coords.astype(float), y_coords.astype(float)))
        
        # Simple ordering - you might want to improve this with proper path finding
        if len(points) > 1:
            points = self.order_centerline_points(points)
        
        return points
    
    def skeletonize(self, mask: np.ndarray) -> np.ndarray:
        """Perform morphological skeletonization"""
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
        
        return skeleton
    
    def order_centerline_points(self, points: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """Order centerline points to form a continuous path"""
        if len(points) <= 1:
            return points
        
        # Simple ordering by x-coordinate
        # For more complex cables, you might want to use proper path algorithms
        points.sort(key=lambda p: p[0])
        
        return points
    
    def coco_to_yolo(self, coco_annotation: Dict, image_width: int, image_height: int) -> str:
        """Convert COCO annotation to YOLO format"""
        bbox = coco_annotation['bbox']
        x, y, w, h = bbox
        
        # Convert to YOLO format (normalized center coordinates)
        center_x = (x + w / 2) / image_width
        center_y = (y + h / 2) / image_height
        norm_w = w / image_width
        norm_h = h / image_height
        
        # YOLO format: class_id center_x center_y width height
        class_id = coco_annotation.get('category_id', 1) - 1  # YOLO uses 0-based indexing
        
        return f"{class_id} {center_x:.6f} {center_y:.6f} {norm_w:.6f} {norm_h:.6f}"
    
    def yolo_to_coco(self, yolo_line: str, image_width: int, image_height: int, annotation_id: int, image_id: int) -> Dict:
        """Convert YOLO annotation to COCO format"""
        parts = yolo_line.strip().split()
        
        if len(parts) != 5:
            raise ValueError("Invalid YOLO annotation format")
        
        class_id, center_x, center_y, norm_w, norm_h = map(float, parts)
        
        # Convert to COCO format
        w = norm_w * image_width
        h = norm_h * image_height
        x = center_x * image_width - w / 2
        y = center_y * image_height - h / 2
        
        return {
            'id': annotation_id,
            'image_id': image_id,
            'category_id': int(class_id) + 1,  # COCO uses 1-based indexing
            'bbox': [x, y, w, h],
            'area': w * h,
            'iscrowd': 0
        }

class DatasetProcessor:
    def __init__(self, dataset_path: str):
        self.dataset_path = Path(dataset_path)
        self.converter = LabelConverter()
    
    def process_session(self, session_path: str, output_format: str = 'both'):
        """Process a single capture session"""
        session_dir = Path(session_path)
        
        if not session_dir.exists():
            raise ValueError(f"Session directory does not exist: {session_dir}")
        
        print(f"Processing session: {session_dir.name}")
        
        # Load dataset info
        info_path = session_dir / 'dataset_info.json'
        if info_path.exists():
            with open(info_path, 'r') as f:
                dataset_info = json.load(f)
        else:
            dataset_info = {}
        
        # Process images and masks
        images_dir = session_dir / 'images'
        masks_dir = session_dir / 'masks'
        output_dir = session_dir / 'processed'
        
        output_dir.mkdir(exist_ok=True)
        
        if output_format in ['coco', 'both']:
            self.create_coco_dataset(images_dir, masks_dir, output_dir, dataset_info)
        
        if output_format in ['yolo', 'both']:
            self.create_yolo_dataset(images_dir, masks_dir, output_dir)
    
    def create_coco_dataset(self, images_dir: Path, masks_dir: Path, output_dir: Path, dataset_info: Dict):
        """Create COCO format dataset"""
        coco_output = output_dir / 'coco'
        coco_output.mkdir(exist_ok=True)
        
        # Initialize COCO structure
        coco_data = {
            'info': {
                'description': dataset_info.get('description', 'Cable Detection Dataset'),
                'version': dataset_info.get('version', '1.0'),
                'date_created': dataset_info.get('date_created', ''),
            },
            'categories': self.converter.coco_categories,
            'images': [],
            'annotations': []
        }
        
        annotation_id = 1
        
        # Process each image
        for img_path in sorted(images_dir.glob('*.jpg')):
            sample_id = int(img_path.stem.split('_')[1])
            mask_path = masks_dir / f'{img_path.stem}.png'
            
            if not mask_path.exists():
                continue
            
            # Read image to get dimensions
            img = cv2.imread(str(img_path))
            height, width = img.shape[:2]
            
            # Add image info
            image_info = {
                'id': sample_id,
                'file_name': img_path.name,
                'width': width,
                'height': height
            }
            coco_data['images'].append(image_info)
            
            # Process mask
            mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
            
            if mask is not None and mask.max() > 0:
                # Convert mask to polygon
                polygons = self.converter.mask_to_polygon(mask)
                
                if polygons:
                    bbox = self.converter.mask_to_bbox(mask)
                    area = float(np.sum(mask > 0))
                    
                    annotation = {
                        'id': annotation_id,
                        'image_id': sample_id,
                        'category_id': 1,
                        'bbox': bbox,
                        'area': area,
                        'iscrowd': 0,
                        'segmentation': polygons
                    }
                    
                    coco_data['annotations'].append(annotation)
                    annotation_id += 1
        
        # Save COCO annotations
        coco_path = coco_output / 'annotations.json'
        with open(coco_path, 'w') as f:
            json.dump(coco_data, f, indent=2)
        
        print(f"COCO dataset saved to: {coco_path}")
        print(f"Images: {len(coco_data['images'])}, Annotations: {len(coco_data['annotations'])}")
    
    def create_yolo_dataset(self, images_dir: Path, masks_dir: Path, output_dir: Path):
        """Create YOLO format dataset"""
        yolo_output = output_dir / 'yolo'
        yolo_output.mkdir(exist_ok=True)
        
        labels_dir = yolo_output / 'labels'
        labels_dir.mkdir(exist_ok=True)
        
        # Process each image
        for img_path in sorted(images_dir.glob('*.jpg')):
            mask_path = masks_dir / f'{img_path.stem}.png'
            
            if not mask_path.exists():
                continue
            
            # Read image to get dimensions
            img = cv2.imread(str(img_path))
            height, width = img.shape[:2]
            
            # Process mask
            mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
            
            if mask is not None and mask.max() > 0:
                bbox = self.converter.mask_to_bbox(mask)
                
                if bbox[2] > 0 and bbox[3] > 0:  # Valid bounding box
                    # Convert to YOLO format
                    yolo_annotation = {
                        'category_id': 1,
                        'bbox': bbox
                    }
                    
                    yolo_line = self.converter.coco_to_yolo(yolo_annotation, width, height)
                    
                    # Save YOLO label file
                    label_path = labels_dir / f'{img_path.stem}.txt'
                    with open(label_path, 'w') as f:
                        f.write(yolo_line + '\n')
        
        # Create classes file
        classes_path = yolo_output / 'classes.txt'
        with open(classes_path, 'w') as f:
            f.write('cable\n')
        
        print(f"YOLO dataset saved to: {yolo_output}")
    
    def extract_centerlines(self, session_path: str):
        """Extract centerlines from all masks in a session"""
        session_dir = Path(session_path)
        masks_dir = session_dir / 'masks'
        centerlines_dir = session_dir / 'centerlines'
        centerlines_dir.mkdir(exist_ok=True)
        
        centerline_data = {}
        
        for mask_path in sorted(masks_dir.glob('*.png')):
            sample_id = mask_path.stem
            
            # Read mask
            mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
            
            if mask is not None and mask.max() > 0:
                # Extract centerline
                centerline = self.converter.mask_to_centerline(mask)
                
                if centerline:
                    centerline_data[sample_id] = {
                        'points': centerline,
                        'num_points': len(centerline)
                    }
                    
                    # Save visualization
                    self.visualize_centerline(mask, centerline, 
                                            centerlines_dir / f'{sample_id}_centerline.png')
        
        # Save centerline data
        centerlines_json = centerlines_dir / 'centerlines.json'
        with open(centerlines_json, 'w') as f:
            json.dump(centerline_data, f, indent=2)
        
        print(f"Extracted centerlines for {len(centerline_data)} samples")
        print(f"Centerline data saved to: {centerlines_json}")
    
    def visualize_centerline(self, mask: np.ndarray, centerline: List[Tuple[float, float]], output_path: Path):
        """Visualize centerline overlay on mask"""
        # Create color image
        vis = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        
        # Draw centerline
        if len(centerline) > 1:
            points = [(int(x), int(y)) for x, y in centerline]
            
            for i in range(len(points) - 1):
                cv2.line(vis, points[i], points[i + 1], (0, 255, 0), 2)
            
            # Mark start and end points
            if points:
                cv2.circle(vis, points[0], 5, (0, 0, 255), -1)  # Red for start
                cv2.circle(vis, points[-1], 5, (255, 0, 0), -1)  # Blue for end
        
        cv2.imwrite(str(output_path), vis)

def main():
    parser = argparse.ArgumentParser(description='Label Tools for Cable Detection Dataset')
    parser.add_argument('command', choices=['process', 'convert', 'centerlines', 'visualize'],
                       help='Command to execute')
    parser.add_argument('--input', required=True, help='Input path')
    parser.add_argument('--output', help='Output path')
    parser.add_argument('--format', choices=['coco', 'yolo', 'both'], default='both',
                       help='Output format')
    
    args = parser.parse_args()
    
    if args.command == 'process':
        processor = DatasetProcessor(args.input)
        processor.process_session(args.input, args.format)
    
    elif args.command == 'centerlines':
        processor = DatasetProcessor(args.input)
        processor.extract_centerlines(args.input)
    
    elif args.command == 'convert':
        # Implement format conversion if needed
        print("Format conversion not implemented yet")
    
    elif args.command == 'visualize':
        # Implement visualization if needed
        print("Visualization not implemented yet")

if __name__ == '__main__':
    main()