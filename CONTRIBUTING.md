# Contributing to Autonomous Vehicle Control Stack

Thank you for your interest in contributing! This document provides guidelines for contributing to this project.

## 🚀 Getting Started

1. **Fork the repository** on GitHub
2. **Clone your fork** locally:
   ```bash
   git clone https://github.com/YOUR_USERNAME/automated-car.git
   cd automated-car
   ```
3. **Create a feature branch**:
   ```bash
   git checkout -b feature/your-feature-name
   ```

## 📋 Development Guidelines

### Code Style

- **Python**: Follow PEP 8 guidelines
- **ROS 2**: Follow [ROS 2 Developer Guide](https://docs.ros.org/en/humble/The-ROS2-Project/Contributing/Developer-Guide.html)
- Use type hints for function parameters and return values
- Keep functions focused and under 50 lines when possible

### Comments

- Write code comments in English
- Avoid redundant or obvious comments
- Document complex algorithms and design decisions

### Commit Messages

Use clear, descriptive commit messages:
```
feat: Add lane change hysteresis to prevent oscillation
fix: Correct HSV threshold for low-light conditions
docs: Update lane_follower parameter documentation
refactor: Extract peak detection into separate method
```

## 🧪 Testing

Before submitting a PR:

1. **Build the packages**:
   ```bash
   colcon build --symlink-install
   ```

2. **Run the tests**:
   ```bash
   colcon test --packages-select automated_car
   colcon test-result --verbose
   ```

3. **Test the demos manually**:
   ```bash
   ros2 launch automated_car_gz demo_lane_sim.launch.py
   ```

## 📝 Pull Request Process

1. Update documentation if you change functionality
2. Add/update tests for new features
3. Ensure all tests pass
4. Update the changelog in `manage.md` if applicable
5. Request review from maintainers

## 🐛 Reporting Issues

When reporting bugs, please include:
- ROS 2 version and OS
- Steps to reproduce
- Expected vs actual behavior
- Relevant log output

## 📚 Documentation

- Update `docs/` when adding new nodes or features
- Keep module documentation in sync with code
- Include usage examples where helpful

## ❓ Questions?

Feel free to open an issue for questions or discussions about the project architecture.
