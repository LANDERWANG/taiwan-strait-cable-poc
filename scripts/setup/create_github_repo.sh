#!/bin/bash

# Create GitHub Repository Setup Script
# This script prepares the project for GitHub publication

set -e

echo "🚀 Setting up Taiwan Strait Cable PoC for GitHub..."

# Check if we're in the right directory
if [ ! -f "README.md" ]; then
    echo "❌ Error: Please run this script from the project root directory"
    exit 1
fi

# Initialize git repository
echo "📝 Initializing Git repository..."
git init

# Create .gitignore
echo "📋 Creating .gitignore..."
cat > .gitignore << 'EOF'
# Build artifacts
build/
install/
log/

# Python
__pycache__/
*.py[cod]
*$py.class
*.so
.Python
env/
venv/
ENV/
env.bak/
venv.bak/

# ROS2
*.bag
*.db3

# IDE
.vscode/
.idea/
*.swp
*.swo
*~

# Data files
data/synthetic/session_*/
data/models/*.pt
data/models/*.onnx
data/calibration/*.yaml

# Docker volumes
docker/volumes/

# Temporary files
*.tmp
*.log
/tmp/
*.pid

# OS
.DS_Store
Thumbs.db

# Large datasets
*.bag
*.mcap
*.rosbag2

# Credentials
secrets/
*.key
*.pem
config/credentials.yaml

# AI/ML artifacts
*.pth
*.ckpt
wandb/
tensorboard_logs/

# UE5/AirSim
Binaries/
Intermediate/
Saved/
Content/
*.uproject
settings.json

# Documentation build
_build/
site/
EOF

# Create LICENSE
echo "⚖️  Creating MIT License..."
cat > LICENSE << 'EOF'
MIT License

Copyright (c) 2024 Taiwan Strait Cable PoC Contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
EOF

# Create contributing guidelines
echo "🤝 Creating CONTRIBUTING.md..."
cat > CONTRIBUTING.md << 'EOF'
# Contributing to Taiwan Strait Cable PoC

Thank you for your interest in contributing to this project! This document outlines the guidelines for contributing.

## Getting Started

1. Fork the repository
2. Clone your fork: `git clone https://github.com/yourusername/taiwan-strait-cable-poc.git`
3. Follow the [Installation Guide](docs/deployment/installation_guide.md)
4. Create a new branch: `git checkout -b feature/your-feature-name`

## Development Guidelines

### Code Style
- Follow ROS2 naming conventions
- Use type hints in Python code
- Document all public functions and classes
- Keep functions focused and small

### Testing
- Write unit tests for new functionality
- Ensure all existing tests pass
- Test on both simulation and real hardware (if available)

### Documentation
- Update documentation for any API changes
- Include examples in docstrings
- Update the changelog

## Submitting Changes

1. Commit your changes with clear, descriptive messages
2. Push to your fork: `git push origin feature/your-feature-name`
3. Create a Pull Request with:
   - Clear description of changes
   - Reference to related issues
   - Screenshots/videos if applicable

## Code of Conduct

Please be respectful and inclusive in all interactions. This project is for research and defensive maritime security purposes only.

## License

By contributing, you agree that your contributions will be licensed under the MIT License.
EOF

# Create issue templates
echo "📋 Creating issue templates..."
mkdir -p .github/ISSUE_TEMPLATE

cat > .github/ISSUE_TEMPLATE/bug_report.md << 'EOF'
---
name: Bug report
about: Create a report to help us improve
title: '[BUG] '
labels: 'bug'
assignees: ''
---

**Describe the bug**
A clear and concise description of what the bug is.

**To Reproduce**
Steps to reproduce the behavior:
1. Launch '...'
2. Run command '...'
3. See error

**Expected behavior**
A clear and concise description of what you expected to happen.

**Screenshots/Logs**
If applicable, add screenshots or log output to help explain your problem.

**Environment:**
- OS: [e.g. Ubuntu 22.04]
- ROS2 Distribution: [e.g. Jazzy]
- Docker version: [e.g. 24.0.5]
- GPU: [e.g. RTX 3080]

**Additional context**
Add any other context about the problem here.
EOF

cat > .github/ISSUE_TEMPLATE/feature_request.md << 'EOF'
---
name: Feature request
about: Suggest an idea for this project
title: '[FEATURE] '
labels: 'enhancement'
assignees: ''
---

**Is your feature request related to a problem? Please describe.**
A clear and concise description of what the problem is.

**Describe the solution you'd like**
A clear and concise description of what you want to happen.

**Describe alternatives you've considered**
A clear and concise description of any alternative solutions or features you've considered.

**Additional context**
Add any other context or screenshots about the feature request here.
EOF

# Create pull request template
cat > .github/pull_request_template.md << 'EOF'
## Description
Brief description of the changes in this PR.

## Type of Change
- [ ] Bug fix (non-breaking change which fixes an issue)
- [ ] New feature (non-breaking change which adds functionality)
- [ ] Breaking change (fix or feature that would cause existing functionality to not work as expected)
- [ ] Documentation update

## Testing
- [ ] Unit tests pass
- [ ] Integration tests pass
- [ ] Manual testing completed

## Checklist
- [ ] My code follows the style guidelines of this project
- [ ] I have performed a self-review of my own code
- [ ] I have commented my code, particularly in hard-to-understand areas
- [ ] I have made corresponding changes to the documentation
- [ ] My changes generate no new warnings
- [ ] Any dependent changes have been merged and published

## Screenshots/Videos
If applicable, add screenshots or videos to demonstrate the changes.

## Related Issues
Fixes #(issue number)
EOF

# Set executable permissions
echo "🔧 Setting executable permissions..."
find scripts/ -name "*.py" -exec chmod +x {} \;
find scripts/ -name "*.sh" -exec chmod +x {} \;
chmod +x docker/entrypoint.sh

# Create data directories with README files
echo "📁 Creating data directories..."
mkdir -p data/{synthetic,models,calibration}

echo "# Synthetic Data Directory
This directory contains generated synthetic datasets for training cable detection models.

Structure:
- session_YYYYMMDD_HHMMSS/: Individual capture sessions
- processed/: Processed datasets in various formats
- archives/: Compressed dataset archives
" > data/synthetic/README.md

echo "# Models Directory
This directory contains trained machine learning models.

Supported formats:
- .pt: PyTorch models
- .onnx: ONNX models for cross-platform inference
- .trt: TensorRT optimized models

Models:
- cable_segmentation.pt: Cable segmentation model
- cable_detection.onnx: Optimized detection model
" > data/models/README.md

echo "# Calibration Directory
This directory contains camera and sensor calibration files.

Files:
- camera_intrinsics.yaml: Camera calibration parameters
- imu_calibration.yaml: IMU calibration data
- system_transforms.yaml: Static transform calibrations
" > data/calibration/README.md

# Create placeholder model files for testing
echo "# Placeholder model file
# Replace with actual trained model
model_type: cable_segmentation
version: 1.0.0
input_size: [640, 640]
classes: [background, cable]
" > data/models/cable_segmentation_info.yaml

# Add all files to git
echo "📦 Adding files to git..."
git add .

# Create initial commit
echo "💾 Creating initial commit..."
git commit -m "Initial commit: Taiwan Strait Cable PoC

- Complete ROS2 workspace with cable detection and tracking
- Docker development environment
- AirSim integration for simulation
- Synthetic data generation pipeline
- Navigation and control systems
- Testing framework and CI/CD
- Comprehensive documentation
- Recovery and reconnection procedures

Ready for deployment and testing."

# Create development branch
echo "🌿 Creating development branch..."
git checkout -b develop

# Create feature branch examples
git checkout -b feature/model-improvements
git checkout develop
git checkout -b feature/navigation-enhancement
git checkout develop
git checkout main

# Display repository statistics
echo "📊 Repository Statistics:"
echo "  Files: $(find . -type f | wc -l)"
echo "  Lines of code: $(find . -name "*.py" -o -name "*.cpp" -o -name "*.hpp" | xargs wc -l | tail -1 | awk '{print $1}')"
echo "  Documentation files: $(find docs/ -name "*.md" | wc -l)"
echo "  ROS2 packages: $(find src/ -name "package.xml" | wc -l)"

# Print next steps
echo ""
echo "🎉 Repository setup complete!"
echo ""
echo "Next steps:"
echo "1. Create a new repository on GitHub"
echo "2. Add the remote: git remote add origin https://github.com/yourusername/taiwan-strait-cable-poc.git"
echo "3. Push the code: git push -u origin main"
echo "4. Push develop branch: git push -u origin develop"
echo "5. Set develop as the default branch on GitHub"
echo "6. Configure GitHub Actions secrets for CI/CD"
echo "7. Create initial release: git tag v1.0.0 && git push origin v1.0.0"
echo ""
echo "Repository is ready for collaboration! 🚀"
EOF

chmod +x /tmp/taiwan-strait-cable-poc/scripts/setup/create_github_repo.sh