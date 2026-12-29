#!/bin/bash
# Build-time changes to the copy of VOOM inside the image (tracked files stay as they are).
set -euo pipefail
cd "$1"
for f in Examples/rgbd_tum_with_ellipse.cc Examples/rgbd_diamond_with_ellipse.cc; do
  # no viewer: there is no display
  sed -i 's/System::RGBD, true, false)/System::RGBD, false, false)/' "$f"
  grep -q 'System::RGBD, false, false)' "$f"
  # also save the refined trajectory of all frames, with upstream's own function
  sed -i 's|^\( *\)SLAM.SaveKeyFrameTrajectoryTUM(.*|&\n\1SLAM.SaveTrajectoryTUM(output_folder + "all_frames_" + output_name + "_tum.txt");|' "$f"
  grep -q 'SLAM.SaveTrajectoryTUM' "$f"
  # diagnostic, off by default: VOOM_FRAME_TIME=<s> is the least time per frame (upstream feeds frames without pacing)
  sed -i 's|^\( *\)if (SLAM.ShouldQuit())|\1if (getenv("VOOM_FRAME_TIME") \&\& ttrack < atof(getenv("VOOM_FRAME_TIME"))) usleep(1e6 * (atof(getenv("VOOM_FRAME_TIME")) - ttrack));\n&|' "$f"
  sed -i '1i #include <unistd.h>' "$f"
  grep -q VOOM_FRAME_TIME "$f"
done
