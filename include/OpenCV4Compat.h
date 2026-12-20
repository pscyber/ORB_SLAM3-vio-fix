#ifndef ORBSLAM3_OPENCV4_COMPAT_H
#define ORBSLAM3_OPENCV4_COMPAT_H
// This 2020 code base uses the legacy OpenCV C API (CvMat, cvCreateMat, ...)
// and the old CV_* colour-conversion constants. OpenCV 4 still ships them in
// the *_c.h headers, but no longer pulls them in from the C++ headers, so this
// header is force-included for every translation unit (see CMakeLists.txt).
#include <opencv2/core/core_c.h>
#include <opencv2/imgproc/types_c.h>
#endif
