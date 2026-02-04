# Assets Directory

This directory contains media files for the project documentation.

## Required Files

- `demo.gif` - Main demo GIF showing lane following behavior
- `architecture.png` - System architecture diagram (optional)

## Creating a Demo GIF

1. Run the simulation:
   ```bash
   ros2 launch automated_car_gz demo_lane_sim.launch.py
   ```

2. Record the Gazebo window using a screen recorder

3. Convert to GIF:
   ```bash
   ffmpeg -i demo.mp4 -vf "fps=10,scale=640:-1" -gifflags +transdiff demo.gif
   ```

4. Optimize the GIF:
   ```bash
   gifsicle -O3 --colors 256 demo.gif -o demo.gif
   ```
