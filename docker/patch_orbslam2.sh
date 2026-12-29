#!/bin/bash
# Build-time changes to ORB-SLAM2: compile on Ubuntu 18.04, run without display, and two switches:
#   ORB_NO_LC=1      no loop closing: the thread is not started and gets no keyframes (the same two lines that VOOM comments out)
#   ORB_RAY_DEPTH=1  LM-Data stores the distance along the ray; convert to z depth as VOOM's Frame.cc does
set -euo pipefail
cd "$1"
sed -i 's/-march=native//g' CMakeLists.txt Thirdparty/DBoW2/CMakeLists.txt Thirdparty/g2o/CMakeLists.txt
sed -i '/#include *<string>/a #include <unistd.h>\n#include <cstdlib>' include/System.h
sed -i 's/pair<const KeyFrame\*, g2o::Sim3>/pair<KeyFrame* const, g2o::Sim3>/' include/LoopClosing.h
for f in src/*.cc Examples/RGB-D/rgbd_tum.cc; do sed -i '1s/^\xEF\xBB\xBF//; 1i #include <unistd.h>\n#include <cstdlib>' "$f"; done
sed -i 's/^\( *\)mptLoopClosing = new thread/\1if(!getenv("ORB_NO_LC")) mptLoopClosing = new thread/' src/System.cc
sed -i 's/^\( *\)mpLoopCloser->InsertKeyFrame/\1if(!getenv("ORB_NO_LC")) mpLoopCloser->InsertKeyFrame/' src/LocalMapping.cc
sed -i 's/^\( *\)mpLoopClosing->RequestReset/\1if(!getenv("ORB_NO_LC")) mpLoopClosing->RequestReset/' src/Tracking.cc
grep -q ORB_NO_LC src/System.cc && grep -q ORB_NO_LC src/LocalMapping.cc && grep -q ORB_NO_LC src/Tracking.cc
sed -i 's/ORB_SLAM2::System::RGBD,true)/ORB_SLAM2::System::RGBD,false)/' Examples/RGB-D/rgbd_tum.cc
grep -q 'RGBD,false)' Examples/RGB-D/rgbd_tum.cc
python3 - <<'PY'
p = 'Examples/RGB-D/rgbd_tum.cc'
s = open(p, encoding='utf-8').read()
# diamond_head and diamond_dji have 16-bit colour images: read them as 8 bit, as VOOM's own loader does
old = 'imRGB = cv::imread(string(argv[3])+"/"+vstrImageFilenamesRGB[ni],CV_LOAD_IMAGE_UNCHANGED);'
assert s.count(old) == 1
s = s.replace(old, old.replace('CV_LOAD_IMAGE_UNCHANGED', 'CV_LOAD_IMAGE_COLOR'))
key = '        double tframe = vTimestamps[ni];\n'
assert s.count(key) == 1
s = s.replace(key, '''        if(getenv("ORB_RAY_DEPTH"))
        {
            imD.convertTo(imD, CV_32F);
            for(int v=0; v<imD.rows; v++)
                for(int u=0; u<imD.cols; u++)
                {
                    const float x = (u-320.0f)/600.0f, y = (v-240.0f)/600.0f;
                    imD.at<float>(v,u) /= sqrt(x*x + y*y + 1);
                }
        }
''' + key)
open(p, 'w', encoding='utf-8').write(s)
PY
