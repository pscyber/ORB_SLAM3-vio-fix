/**
* This file is part of ORB-SLAM3
*
* Copyright (C) 2017-2020 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
* Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
*
* ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
* License as published by the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
* the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License along with ORB-SLAM3.
* If not, see <http://www.gnu.org/licenses/>.
*/


#include "Tracking.h"

#include<opencv2/core/core.hpp>
#include<opencv2/features2d/features2d.hpp>

#include"ORBmatcher.h"
#include"FrameDrawer.h"
#include"Converter.h"
#include"Initializer.h"
#include"G2oTypes.h"
#include"Optimizer.h"
#include"PnPsolver.h"

#include<iostream>

#include<mutex>
#include<chrono>
#include<unordered_map>
#include<algorithm>
#include<cmath>
#include<cstdlib>
#include <include/CameraModels/Pinhole.h>
#include <include/CameraModels/KannalaBrandt8.h>
#include <include/MLPnPsolver.h>


using namespace std;

namespace ORB_SLAM3
{


Tracking::Tracking(System *pSys, ORBVocabulary* pVoc, FrameDrawer *pFrameDrawer, MapDrawer *pMapDrawer, Atlas *pAtlas, KeyFrameDatabase* pKFDB, const string &strSettingPath, const int sensor, const string &_nameSeq):
    mState(NO_IMAGES_YET), mSensor(sensor), mTrackedFr(0), mbStep(false),
    mbOnlyTracking(false), mbMapUpdated(false), mbVO(false), mpORBVocabulary(pVoc), mpKeyFrameDB(pKFDB),
    mpInitializer(static_cast<Initializer*>(NULL)), mpSystem(pSys), mpViewer(NULL),
    mpFrameDrawer(pFrameDrawer), mpMapDrawer(pMapDrawer), mpAtlas(pAtlas), mnLastRelocFrameId(0), time_recently_lost(5.0),
    mnInitialFrameId(0), mbCreatedMap(false), mnFirstFrameId(0), mpCamera2(nullptr)
{
    // Load camera parameters from settings file
    cv::FileStorage fSettings(strSettingPath, cv::FileStorage::READ);

    cv::Mat DistCoef = cv::Mat::zeros(4,1,CV_32F);

    string sCameraName = fSettings["Camera.type"];
    if(sCameraName == "PinHole"){
        float fx = fSettings["Camera.fx"];
        float fy = fSettings["Camera.fy"];
        float cx = fSettings["Camera.cx"];
        float cy = fSettings["Camera.cy"];

        vector<float> vCamCalib{fx,fy,cx,cy};

        mpCamera = new Pinhole(vCamCalib);

        mpAtlas->AddCamera(mpCamera);

        DistCoef.at<float>(0) = fSettings["Camera.k1"];
        DistCoef.at<float>(1) = fSettings["Camera.k2"];
        DistCoef.at<float>(2) = fSettings["Camera.p1"];
        DistCoef.at<float>(3) = fSettings["Camera.p2"];
    }
    if(sCameraName == "KannalaBrandt8"){
        float fx = fSettings["Camera.fx"];
        float fy = fSettings["Camera.fy"];
        float cx = fSettings["Camera.cx"];
        float cy = fSettings["Camera.cy"];

        float K1 = fSettings["Camera.k1"];
        float K2 = fSettings["Camera.k2"];
        float K3 = fSettings["Camera.k3"];
        float K4 = fSettings["Camera.k4"];

        vector<float> vCamCalib{fx,fy,cx,cy,K1,K2,K3,K4};

        mpCamera = new KannalaBrandt8(vCamCalib);

        mpAtlas->AddCamera(mpCamera);

        if(sensor==System::STEREO || sensor==System::IMU_STEREO){
            //Right camera
            fx = fSettings["Camera2.fx"];
            fy = fSettings["Camera2.fy"];
            cx = fSettings["Camera2.cx"];
            cy = fSettings["Camera2.cy"];

            K1 = fSettings["Camera2.k1"];
            K2 = fSettings["Camera2.k2"];
            K3 = fSettings["Camera2.k3"];
            K4 = fSettings["Camera2.k4"];

            cout << endl << "Camera2 Parameters: " << endl;
            cout << "- fx: " << fx << endl;
            cout << "- fy: " << fy << endl;
            cout << "- cx: " << cx << endl;
            cout << "- cy: " << cy << endl;

            vector<float> vCamCalib2{fx,fy,cx,cy,K1,K2,K3,K4};

            mpCamera2 = new KannalaBrandt8(vCamCalib2);

            mpAtlas->AddCamera(mpCamera2);

            int leftLappingBegin = fSettings["Camera.lappingBegin"];
            int leftLappingEnd = fSettings["Camera.lappingEnd"];

            int rightLappingBegin = fSettings["Camera2.lappingBegin"];
            int rightLappingEnd = fSettings["Camera2.lappingEnd"];

            static_cast<KannalaBrandt8*>(mpCamera)->mvLappingArea[0] = leftLappingBegin;
            static_cast<KannalaBrandt8*>(mpCamera)->mvLappingArea[1] = leftLappingEnd;

            static_cast<KannalaBrandt8*>(mpCamera2)->mvLappingArea[0] = rightLappingBegin;
            static_cast<KannalaBrandt8*>(mpCamera2)->mvLappingArea[1] = rightLappingEnd;

            fSettings["Tlr"] >> mTlr;
            cout << "- mTlr: \n" << mTlr << endl;
            mpFrameDrawer->both = true;
        }
    }

    float fx = fSettings["Camera.fx"];
    float fy = fSettings["Camera.fy"];
    float cx = fSettings["Camera.cx"];
    float cy = fSettings["Camera.cy"];

    cv::Mat K = cv::Mat::eye(3,3,CV_32F);
    K.at<float>(0,0) = fx;
    K.at<float>(1,1) = fy;
    K.at<float>(0,2) = cx;
    K.at<float>(1,2) = cy;
    K.copyTo(mK);

    const float k3 = fSettings["Camera.k3"];

    if(k3!=0)
    {
        DistCoef.resize(5);
        DistCoef.at<float>(4) = k3;
    }

    DistCoef.copyTo(mDistCoef);

    mbf = fSettings["Camera.bf"];

    float fps = fSettings["Camera.fps"];
    if(fps==0)
        fps=30;

    // Max/Min Frames to insert keyframes and to check relocalisation
    mMinFrames = 0;
    mMaxFrames = fps;

    cout << endl << "Camera Parameters: " << endl;
    cout << "- fx: " << fx << endl;
    cout << "- fy: " << fy << endl;
    cout << "- cx: " << cx << endl;
    cout << "- cy: " << cy << endl;
    cout << "- bf: " << mbf << endl;
    cout << "- k1: " << DistCoef.at<float>(0) << endl;
    cout << "- k2: " << DistCoef.at<float>(1) << endl;


    cout << "- p1: " << DistCoef.at<float>(2) << endl;
    cout << "- p2: " << DistCoef.at<float>(3) << endl;

    if(DistCoef.rows==5)
        cout << "- k3: " << DistCoef.at<float>(4) << endl;



    cout << "- fps: " << fps << endl;


    int nRGB = fSettings["Camera.RGB"];
    mbRGB = nRGB;

    if(mbRGB)
        cout << "- color order: RGB (ignored if grayscale)" << endl;
    else
        cout << "- color order: BGR (ignored if grayscale)" << endl;

    // Load ORB parameters

    int nFeatures = fSettings["ORBextractor.nFeatures"];
    float fScaleFactor = fSettings["ORBextractor.scaleFactor"];
    int nLevels = fSettings["ORBextractor.nLevels"];
    int fIniThFAST = fSettings["ORBextractor.iniThFAST"];
    int fMinThFAST = fSettings["ORBextractor.minThFAST"];

    mpORBextractorLeft = new ORBextractor(nFeatures,fScaleFactor,nLevels,fIniThFAST,fMinThFAST);

    if(sensor==System::STEREO || sensor==System::IMU_STEREO)
        mpORBextractorRight = new ORBextractor(nFeatures,fScaleFactor,nLevels,fIniThFAST,fMinThFAST);

    if(sensor==System::MONOCULAR || sensor==System::IMU_MONOCULAR)
        mpIniORBextractor = new ORBextractor(5*nFeatures,fScaleFactor,nLevels,fIniThFAST,fMinThFAST);

    initID = 0; lastID = 0;

    cout << endl << "ORB Extractor Parameters: " << endl;
    cout << "- Number of Features: " << nFeatures << endl;
    cout << "- Scale Levels: " << nLevels << endl;
    cout << "- Scale Factor: " << fScaleFactor << endl;
    cout << "- Initial Fast Threshold: " << fIniThFAST << endl;
    cout << "- Minimum Fast Threshold: " << fMinThFAST << endl;

    if(sensor==System::STEREO || sensor==System::RGBD || sensor==System::IMU_STEREO)
    {
        mThDepth = mbf*(float)fSettings["ThDepth"]/fx;
        cout << endl << "Depth Threshold (Close/Far Points): " << mThDepth << endl;
    }

    if(sensor==System::RGBD)
    {
        mDepthMapFactor = fSettings["DepthMapFactor"];
        if(fabs(mDepthMapFactor)<1e-5)
            mDepthMapFactor=1;
        else
            mDepthMapFactor = 1.0f/mDepthMapFactor;
    }

    // The camera<->body extrinsic is also needed when no inertial estimator runs.
    // In the monocular architecture the body pose comes from the LiDAR channel and
    // the camera pose is T_cw = T_bc * T_wb^-1, i.e. exactly what
    // Frame::SetImuPoseVelocity()/GetImuPose() compute *through this Calib*.
    // Without it Calib() leaves Tcb empty, and both functions throw
    // (measured: rowRange on an empty Mat -> "(-215) m.dims >= 2"; Tcb*Tbw ->
    // "(-5) One or more matrix operands are empty"). The noise terms are unused
    // unless an inertial estimator runs, so the same block serves both sensors.
    if(sensor==System::IMU_MONOCULAR || sensor==System::IMU_STEREO || sensor==System::MONOCULAR)
    {
        cv::Mat Tbc;
        fSettings["Tbc"] >> Tbc;
        cout << endl;

        cout << "Left camera to Imu Transform (Tbc): " << endl << Tbc << endl;

        float freq, Ng, Na, Ngw, Naw;
        fSettings["IMU.Frequency"] >> freq;
        fSettings["IMU.NoiseGyro"] >> Ng;
        fSettings["IMU.NoiseAcc"] >> Na;
        fSettings["IMU.GyroWalk"] >> Ngw;
        fSettings["IMU.AccWalk"] >> Naw;

        const float sf = sqrt(freq);
        cout << endl;
        cout << "IMU frequency: " << freq << " Hz" << endl;
        cout << "IMU gyro noise: " << Ng << " rad/s/sqrt(Hz)" << endl;
        cout << "IMU gyro walk: " << Ngw << " rad/s^2/sqrt(Hz)" << endl;
        cout << "IMU accelerometer noise: " << Na << " m/s^2/sqrt(Hz)" << endl;
        cout << "IMU accelerometer walk: " << Naw << " m/s^3/sqrt(Hz)" << endl;

        mpImuCalib = new IMU::Calib(Tbc,Ng*sf,Na*sf,Ngw/sf,Naw/sf);

        if(sensor==System::IMU_MONOCULAR || sensor==System::IMU_STEREO)
        {
            mpImuPreintegratedFromLastKF = new IMU::Preintegrated(InitialBias(),*mpImuCalib);
            mnFramesToResetIMU = mMaxFrames;
        }
    }

    mbInitWith3KFs = false;


    //Test Images
    if((mSensor == System::STEREO || mSensor == System::IMU_STEREO) && sCameraName == "PinHole")
    {
        cv::Mat K_l, K_r, P_l, P_r, R_l, R_r, D_l, D_r;
        fSettings["LEFT.K"] >> K_l;
        fSettings["RIGHT.K"] >> K_r;

        fSettings["LEFT.P"] >> P_l;
        fSettings["RIGHT.P"] >> P_r;

        fSettings["LEFT.R"] >> R_l;
        fSettings["RIGHT.R"] >> R_r;

        fSettings["LEFT.D"] >> D_l;
        fSettings["RIGHT.D"] >> D_r;

        int rows_l = fSettings["LEFT.height"];
        int cols_l = fSettings["LEFT.width"];
        int rows_r = fSettings["RIGHT.height"];
        int cols_r = fSettings["RIGHT.width"];

        // M1r y M2r son los outputs (igual para l)
        // M1r y M2r son las matrices relativas al mapeo correspondiente a la rectificación de mapa en el eje X e Y respectivamente
        cv::initUndistortRectifyMap(K_l,D_l,R_l,P_l.rowRange(0,3).colRange(0,3),cv::Size(cols_l,rows_l),CV_32F,M1l,M2l);
        cv::initUndistortRectifyMap(K_r,D_r,R_r,P_r.rowRange(0,3).colRange(0,3),cv::Size(cols_r,rows_r),CV_32F,M1r,M2r);
    }
    else
    {
        int cols = 752;
        int rows = 480;
        cv::Mat R_l = cv::Mat::eye(3, 3, CV_32F);
    }

    mnNumDataset = 0;

    //f_track_stats.open("tracking_stats"+ _nameSeq + ".txt");
    /*f_track_stats.open("tracking_stats.txt");
    f_track_stats << "# timestamp, Num KF local, Num MP local, time" << endl;
    f_track_stats << fixed ;*/

#ifdef SAVE_TIMES
    f_track_times.open("tracking_times.txt");
    f_track_times << "# ORB_Ext(ms), Stereo matching(ms), Preintegrate_IMU(ms), Pose pred(ms), LocalMap_track(ms), NewKF_dec(ms)" << endl;
    f_track_times << fixed ;
#endif
}

Tracking::~Tracking()
{
    //f_track_stats.close();
#ifdef SAVE_TIMES
    f_track_times.close();
#endif
}

void Tracking::SetLocalMapper(LocalMapping *pLocalMapper)
{
    mpLocalMapper=pLocalMapper;
}

void Tracking::SetLoopClosing(LoopClosing *pLoopClosing)
{
    mpLoopClosing=pLoopClosing;
}

void Tracking::SetViewer(Viewer *pViewer)
{
    mpViewer=pViewer;
}

void Tracking::SetStepByStep(bool bSet)
{
    bStepByStep = bSet;
}



cv::Mat Tracking::GrabImageStereo(const cv::Mat &imRectLeft, const cv::Mat &imRectRight, const double &timestamp, string filename)
{
    mImGray = imRectLeft;
    cv::Mat imGrayRight = imRectRight;
    mImRight = imRectRight;

    if(mImGray.channels()==3)
    {
        if(mbRGB)
        {
            cvtColor(mImGray,mImGray,CV_RGB2GRAY);
            cvtColor(imGrayRight,imGrayRight,CV_RGB2GRAY);
        }
        else
        {
            cvtColor(mImGray,mImGray,CV_BGR2GRAY);
            cvtColor(imGrayRight,imGrayRight,CV_BGR2GRAY);
        }
    }
    else if(mImGray.channels()==4)
    {
        if(mbRGB)
        {
            cvtColor(mImGray,mImGray,CV_RGBA2GRAY);
            cvtColor(imGrayRight,imGrayRight,CV_RGBA2GRAY);
        }
        else
        {
            cvtColor(mImGray,mImGray,CV_BGRA2GRAY);
            cvtColor(imGrayRight,imGrayRight,CV_BGRA2GRAY);
        }
    }

    if (mSensor == System::STEREO && !mpCamera2)
        mCurrentFrame = Frame(mImGray,imGrayRight,timestamp,mpORBextractorLeft,mpORBextractorRight,mpORBVocabulary,mK,mDistCoef,mbf,mThDepth,mpCamera);
    else if(mSensor == System::STEREO && mpCamera2)
        mCurrentFrame = Frame(mImGray,imGrayRight,timestamp,mpORBextractorLeft,mpORBextractorRight,mpORBVocabulary,mK,mDistCoef,mbf,mThDepth,mpCamera,mpCamera2,mTlr);
    else if(mSensor == System::IMU_STEREO && !mpCamera2)
        mCurrentFrame = Frame(mImGray,imGrayRight,timestamp,mpORBextractorLeft,mpORBextractorRight,mpORBVocabulary,mK,mDistCoef,mbf,mThDepth,mpCamera,&mLastFrame,*mpImuCalib);
    else if(mSensor == System::IMU_STEREO && mpCamera2)
        mCurrentFrame = Frame(mImGray,imGrayRight,timestamp,mpORBextractorLeft,mpORBextractorRight,mpORBVocabulary,mK,mDistCoef,mbf,mThDepth,mpCamera,mpCamera2,mTlr,&mLastFrame,*mpImuCalib);

    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    mCurrentFrame.mNameFile = filename;
    mCurrentFrame.mnDataset = mnNumDataset;

    Track();

    std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();

    double t_track = std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(t1 - t0).count();

    /*cout << "trracking time: " << t_track << endl;
    f_track_stats << setprecision(0) << mCurrentFrame.mTimeStamp*1e9 << ",";
    f_track_stats << mvpLocalKeyFrames.size() << ",";
    f_track_stats << mvpLocalMapPoints.size() << ",";
    f_track_stats << setprecision(6) << t_track << endl;*/

#ifdef SAVE_TIMES
    f_track_times << mCurrentFrame.mTimeORB_Ext << ",";
    f_track_times << mCurrentFrame.mTimeStereoMatch << ",";
    f_track_times << mTime_PreIntIMU << ",";
    f_track_times << mTime_PosePred << ",";
    f_track_times << mTime_LocalMapTrack << ",";
    f_track_times << mTime_NewKF_Dec << ",";
    f_track_times << t_track << endl;
#endif

    return mCurrentFrame.mTcw.clone();
}


cv::Mat Tracking::GrabImageRGBD(const cv::Mat &imRGB,const cv::Mat &imD, const double &timestamp, string filename)
{
    mImGray = imRGB;
    cv::Mat imDepth = imD;

    if(mImGray.channels()==3)
    {
        if(mbRGB)
            cvtColor(mImGray,mImGray,CV_RGB2GRAY);
        else
            cvtColor(mImGray,mImGray,CV_BGR2GRAY);
    }
    else if(mImGray.channels()==4)
    {
        if(mbRGB)
            cvtColor(mImGray,mImGray,CV_RGBA2GRAY);
        else
            cvtColor(mImGray,mImGray,CV_BGRA2GRAY);
    }

    if((fabs(mDepthMapFactor-1.0f)>1e-5) || imDepth.type()!=CV_32F)
        imDepth.convertTo(imDepth,CV_32F,mDepthMapFactor);

    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    mCurrentFrame = Frame(mImGray,imDepth,timestamp,mpORBextractorLeft,mpORBVocabulary,mK,mDistCoef,mbf,mThDepth);

    mCurrentFrame.mNameFile = filename;
    mCurrentFrame.mnDataset = mnNumDataset;


    Track();

    std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();

    double t_track = std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(t1 - t0).count();

    /*f_track_stats << setprecision(0) << mCurrentFrame.mTimeStamp*1e9 << ",";
    f_track_stats << mvpLocalKeyFrames.size() << ",";
    f_track_stats << mvpLocalMapPoints.size() << ",";
    f_track_stats << setprecision(6) << t_track << endl;*/

#ifdef SAVE_TIMES
    f_track_times << mCurrentFrame.mTimeORB_Ext << ",";
    f_track_times << mCurrentFrame.mTimeStereoMatch << ",";
    f_track_times << mTime_PreIntIMU << ",";
    f_track_times << mTime_PosePred << ",";
    f_track_times << mTime_LocalMapTrack << ",";
    f_track_times << mTime_NewKF_Dec << ",";
    f_track_times << t_track << endl;
#endif

    return mCurrentFrame.mTcw.clone();
}


cv::Mat Tracking::GrabImageMonocular(const cv::Mat &im, const double &timestamp, string filename)
{
    mImGray = im;

    if(mImGray.channels()==3)
    {
        if(mbRGB)
            cvtColor(mImGray,mImGray,CV_RGB2GRAY);
        else
            cvtColor(mImGray,mImGray,CV_BGR2GRAY);
    }
    else if(mImGray.channels()==4)
    {
        if(mbRGB)
            cvtColor(mImGray,mImGray,CV_RGBA2GRAY);
        else
            cvtColor(mImGray,mImGray,CV_BGRA2GRAY);
    }

    if (mSensor == System::MONOCULAR)
    {
        // The calibration is passed even though no inertial state is estimated:
        // it is what makes Frame::GetImuPose()/SetImuPoseVelocity() well defined
        // (they bridge the camera pose and the body pose through Tcb), and the
        // body pose is the quantity the LiDAR channel produces. Frame only copies
        // mVw from pPrevF, so the extra argument changes nothing else.
        if(mState==NOT_INITIALIZED || mState==NO_IMAGES_YET ||(lastID - initID) < mMaxFrames)
            mCurrentFrame = Frame(mImGray,timestamp,mpIniORBextractor,mpORBVocabulary,mpCamera,mDistCoef,mbf,mThDepth,&mLastFrame,*mpImuCalib);
        else
            mCurrentFrame = Frame(mImGray,timestamp,mpORBextractorLeft,mpORBVocabulary,mpCamera,mDistCoef,mbf,mThDepth,&mLastFrame,*mpImuCalib);
    }
    else if(mSensor == System::IMU_MONOCULAR)
    {
        if(mState==NOT_INITIALIZED || mState==NO_IMAGES_YET)
        {
            cout << "init extractor" << endl;
            mCurrentFrame = Frame(mImGray,timestamp,mpIniORBextractor,mpORBVocabulary,mpCamera,mDistCoef,mbf,mThDepth,&mLastFrame,*mpImuCalib);
        }
        else
            mCurrentFrame = Frame(mImGray,timestamp,mpORBextractorLeft,mpORBVocabulary,mpCamera,mDistCoef,mbf,mThDepth,&mLastFrame,*mpImuCalib);
    }

    if (mState==NO_IMAGES_YET)
        t0=timestamp;

    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();

    mCurrentFrame.mNameFile = filename;
    mCurrentFrame.mnDataset = mnNumDataset;

    lastID = mCurrentFrame.mnId;
    Track();
    LogPoseProvenance();   // attribute any jump to the branch that caused it

    std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();

    double t_track = std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(t1 - t0).count();

    /*f_track_stats << setprecision(0) << mCurrentFrame.mTimeStamp*1e9 << ",";
    f_track_stats << mvpLocalKeyFrames.size() << ",";
    f_track_stats << mvpLocalMapPoints.size() << ",";
    f_track_stats << setprecision(6) << t_track << endl;*/

#ifdef SAVE_TIMES
    f_track_times << mCurrentFrame.mTimeORB_Ext << ",";
    f_track_times << mCurrentFrame.mTimeStereoMatch << ",";
    f_track_times << mTime_PreIntIMU << ",";
    f_track_times << mTime_PosePred << ",";
    f_track_times << mTime_LocalMapTrack << ",";
    f_track_times << mTime_NewKF_Dec << ",";
    f_track_times << t_track << endl;
#endif

    return mCurrentFrame.mTcw.clone();
}


void Tracking::GrabImuData(const IMU::Point &imuMeasurement)
{
    unique_lock<mutex> lock(mMutexImuQueue);
    mlQueueImuData.push_back(imuMeasurement);

    // [F11 TD-EST] keep a raw window for the online time-offset estimator
    mTdImuBuf.push_back(imuMeasurement);
    while(!mTdImuBuf.empty() && mTdImuBuf.front().t < imuMeasurement.t - 10.0)
        mTdImuBuf.pop_front();
}

// [F11 TD-EST] Online camera-IMU time-offset estimate.
//
// For every consecutive keyframe pair, compare the VISUAL relative rotation
// (R_wb(prev)^T * R_wb(cur), body frame, so it is directly comparable with a gyro
// integral) against the gyro integrated over [t1+delta, t2+delta], and accumulate
// the misalignment angle for a grid of delta. The argmin is the residual offset:
// positive delta means "the images were actually taken delta seconds later than
// the timestamps say".
//
// Why here and not in the BA: this is the cheapest observable channel (rotations
// integrate cleanly, the gyro noise is small) and it needs no g2o vertex. What it
// CANNOT do is give an absolute truth: the keyframe poses it compares against come
// from a pipeline that already used an assumed offset, so it measures the RESIDUAL
// relative to that assumption. Offline (tools/joint_td_bg.py) the same estimator
// gave ~-0.05 s on this sequence while the operator's independent algorithms and
// the dataset's own calibration say the offset is 0.1 s -- a 0.05 s = half a frame
// discrepancy that has not been explained yet. Treat the number as a monitor.
//
// ORB3_TD_EST=0 disables it.
void Tracking::EstimateTimeOffsetOnline(KeyFrame *pKFPrev, KeyFrame *pKFCur)
{
    static const bool on = []() {
        const char *e = getenv("ORB3_TD_EST");
        return (e == nullptr) ? true : (std::atoi(e) != 0);
    }();
    static const double dlim = 0.15, dstep = 0.005;
    static const int nb = (int)((2.0*dlim)/dstep) + 1;
    static std::vector<double> cost;
    static int nPairs = 0;
    if(!on) return;
    // [GUARD-STEREO-FIX] KeyFrame::GetImuRotation() below is
    // Twc.rowRange(0,3).colRange(0,3)*mImuCalib.Tcb.rowRange(0,3).colRange(0,3) and
    // mImuCalib.Tcb is EMPTY when there is no IMU (pure STEREO/RGBD/MONOCULAR), so
    // rowRange(0,3) throws cv::Exception (m.dims >= 2) instead of returning an empty Mat.
    if(!(mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO)) return;
    if(!pKFPrev || !pKFCur) return;

    const double t1 = pKFPrev->mTimeStamp, t2 = pKFCur->mTimeStamp;
    const double dt_kf = t2 - t1;
    if(!(dt_kf > 0.02) || dt_kf > 1.0) return;

    cv::Mat R1 = pKFPrev->GetImuRotation(), R2 = pKFCur->GetImuRotation();
    if(R1.empty() || R2.empty() || R1.rows != 3 || R2.rows != 3) return;
    const cv::Mat dRvis = R1.t() * R2;

    if(mTdImuBuf.empty() || mTdImuBuf.front().t > t1 - dlim) return;   // buffer too short
    if((int)cost.size() != nb) { cost.assign(nb, 0.0); nPairs = 0; }

    for(int k = 0; k < nb; k++)
    {
        const double delta = -dlim + k*dstep;
        const double ta = t1 + delta, tb = t2 + delta;
        cv::Mat Rimu = cv::Mat::eye(3,3,CV_32F);
        double tp = ta;
        cv::Point3f wp(0.f,0.f,0.f);
        bool haveW = false;
        for(const IMU::Point &m : mTdImuBuf)
        {
            if(m.t < ta) { wp = m.w; haveW = true; continue; }
            if(m.t > tb) break;
            const double dt = m.t - tp;
            if(dt > 0.0 && haveW)
                Rimu = Rimu * IMU::ExpSO3((float)(wp.x*dt),(float)(wp.y*dt),(float)(wp.z*dt));
            tp = m.t; wp = m.w; haveW = true;
        }
        if(tb > tp && haveW)
            Rimu = Rimu * IMU::ExpSO3((float)(wp.x*(tb-tp)),(float)(wp.y*(tb-tp)),(float)(wp.z*(tb-tp)));

        const cv::Mat dR = dRvis.t() * Rimu;
        double tr = 0.5*((double)dR.at<float>(0,0)+(double)dR.at<float>(1,1)+(double)dR.at<float>(2,2)-1.0);
        tr = std::max(-1.0, std::min(1.0, tr));
        cost[k] += std::acos(tr);
    }

    ++nPairs;
    if(nPairs % 10 == 0)
    {
        int kb = 0;
        for(int k = 1; k < nb; k++) if(cost[k] < cost[kb]) kb = k;
        const double bestDelta = -dlim + kb*dstep;
        const double bestCost = cost[kb] / (double)nPairs * 180.0 / M_PI;
        const double zeroCost = cost[(nb-1)/2] / (double)nPairs * 180.0 / M_PI;
        static double lastReported = 0.0;
        lastReported = bestDelta;
        cout << "[F11 TD-EST] kf " << pKFCur->mnId << " pairs=" << nPairs
             << "  residual dtd=" << std::fixed << std::setprecision(3) << bestDelta
             << " s  (cost " << std::setprecision(3) << bestCost
             << " deg vs " << zeroCost << " deg at dtd=0)" << endl;
    }
}

void Tracking::PreintegrateIMU()
{
    //cout << "start preintegration" << endl;

    if(!mCurrentFrame.mpPrevFrame)
    {
        Verbose::PrintMess("non prev frame ", Verbose::VERBOSITY_NORMAL);
        mCurrentFrame.setIntegrated();
        return;
    }

    // cout << "start loop. Total meas:" << mlQueueImuData.size() << endl;

    mvImuFromLastFrame.clear();
    mvImuFromLastFrame.reserve(mlQueueImuData.size());
    if(mlQueueImuData.size() == 0)
    {
        Verbose::PrintMess("Not IMU data in mlQueueImuData!!", Verbose::VERBOSITY_NORMAL);
        mCurrentFrame.setIntegrated();
        return;
    }

    while(true)
    {
        bool bSleep = false;
        {
            unique_lock<mutex> lock(mMutexImuQueue);
            if(!mlQueueImuData.empty())
            {
                IMU::Point* m = &mlQueueImuData.front();
                cout.precision(17);
                if(m->t<mCurrentFrame.mpPrevFrame->mTimeStamp-0.001l)
                {
                    mlQueueImuData.pop_front();
                }
                else if(m->t<mCurrentFrame.mTimeStamp-0.001l)
                {
                    mvImuFromLastFrame.push_back(*m);
                    mlQueueImuData.pop_front();
                }
                else
                {
                    mvImuFromLastFrame.push_back(*m);
                    break;
                }
            }
            else
            {
                break;
                bSleep = true;
            }
        }
        if(bSleep)
            usleep(500);
    }


    const int n = mvImuFromLastFrame.size()-1;
    IMU::Preintegrated* pImuPreintegratedFromLastFrame = new IMU::Preintegrated(mLastFrame.mImuBias,mCurrentFrame.mImuCalib);

    for(int i=0; i<n; i++)
    {
        float tstep;
        cv::Point3f acc, angVel;
        if((i==0) && (i<(n-1)))
        {
            float tab = mvImuFromLastFrame[i+1].t-mvImuFromLastFrame[i].t;
            float tini = mvImuFromLastFrame[i].t-mCurrentFrame.mpPrevFrame->mTimeStamp;
            acc = (mvImuFromLastFrame[i].a+mvImuFromLastFrame[i+1].a-
                    (mvImuFromLastFrame[i+1].a-mvImuFromLastFrame[i].a)*(tini/tab))*0.5f;
            angVel = (mvImuFromLastFrame[i].w+mvImuFromLastFrame[i+1].w-
                    (mvImuFromLastFrame[i+1].w-mvImuFromLastFrame[i].w)*(tini/tab))*0.5f;
            tstep = mvImuFromLastFrame[i+1].t-mCurrentFrame.mpPrevFrame->mTimeStamp;
        }
        else if(i<(n-1))
        {
            acc = (mvImuFromLastFrame[i].a+mvImuFromLastFrame[i+1].a)*0.5f;
            angVel = (mvImuFromLastFrame[i].w+mvImuFromLastFrame[i+1].w)*0.5f;
            tstep = mvImuFromLastFrame[i+1].t-mvImuFromLastFrame[i].t;
        }
        else if((i>0) && (i==(n-1)))
        {
            float tab = mvImuFromLastFrame[i+1].t-mvImuFromLastFrame[i].t;
            float tend = mvImuFromLastFrame[i+1].t-mCurrentFrame.mTimeStamp;
            acc = (mvImuFromLastFrame[i].a+mvImuFromLastFrame[i+1].a-
                    (mvImuFromLastFrame[i+1].a-mvImuFromLastFrame[i].a)*(tend/tab))*0.5f;
            angVel = (mvImuFromLastFrame[i].w+mvImuFromLastFrame[i+1].w-
                    (mvImuFromLastFrame[i+1].w-mvImuFromLastFrame[i].w)*(tend/tab))*0.5f;
            tstep = mCurrentFrame.mTimeStamp-mvImuFromLastFrame[i].t;
        }
        else if((i==0) && (i==(n-1)))
        {
            acc = mvImuFromLastFrame[i].a;
            angVel = mvImuFromLastFrame[i].w;
            tstep = mCurrentFrame.mTimeStamp-mCurrentFrame.mpPrevFrame->mTimeStamp;
        }

        // [F10] same upstream pattern as in PredictStateIMU(): the code DETECTS a
        // null mpImuPreintegratedFromLastKF, prints about it, and then dereferences
        // it anyway. Keep integrating the per-frame one (pImuPreintegratedFromLastFrame
        // is created a few lines above and is never null), skip the keyframe one.
        if (!mpImuPreintegratedFromLastKF)
        {
            cout << "mpImuPreintegratedFromLastKF does not exist" << endl;
        }
        else
            mpImuPreintegratedFromLastKF->IntegrateNewMeasurement(acc,angVel,tstep);
        pImuPreintegratedFromLastFrame->IntegrateNewMeasurement(acc,angVel,tstep);
    }

    mCurrentFrame.mpImuPreintegratedFrame = pImuPreintegratedFromLastFrame;
    mCurrentFrame.mpImuPreintegrated = mpImuPreintegratedFromLastKF;
    mCurrentFrame.mpLastKeyFrame = mpLastKeyFrame;

    if(!mpLastKeyFrame)
    {
        cout << "last KF is empty!" << endl;
    }
    mCurrentFrame.setIntegrated();

    Verbose::PrintMess("Preintegration is finished!! ", Verbose::VERBOSITY_DEBUG);
}


// Bound the inertial prediction. The estimator follows this prediction to
// within a centimetre, so an implausible prediction is not corrected downstream
// -- it is simply executed, and lands in the trajectory as a jump. Reference
// bound: FAST-LIVO2 LiDAR-only on CBD_Building_01 never moves more than 8.01 cm
// between frames. A predicted position further than ORB3_PRED_MAX_STEP
// (default 0.35 m) from the last frame's position is replaced by a
// constant-velocity extrapolation from that frame, the least-assumption
// fallback available here. ORB3_PRED_BOUND=0 disables it.
// Derive the body (IMU) pose directly from Frame::mTcw, i.e. Tbw = Tcb^-1 * Tcw.
// Frame::GetImuPosition()/GetCameraCenter() read mOw/mRwc, which are only
// refreshed by UpdatePoseMatrices(); if any path writes mTcw without calling it,
// those accessors silently return stale values. Every measurement in this file
// is therefore taken from mTcw, and ImuPosFromTcw() is cross-checked against
// GetImuPosition() so such a desync becomes visible instead of silent.
static bool ImuPoseFromTcw(const Frame &f, cv::Mat &Rwb, cv::Mat &twb)
{
    if (f.mTcw.empty() || f.mTcw.rows != 4) return false;
    if (f.mImuCalib.Tcb.empty()) return false;
    cv::Mat Tbw = f.mImuCalib.Tcb.inv() * f.mTcw;
    Tbw.convertTo(Tbw, CV_32F);
    Rwb = Tbw.rowRange(0, 3).colRange(0, 3).clone();
    twb = Tbw.rowRange(0, 3).col(3).clone();
    return true;
}

// Bound the predicted velocity. The runaway runs are velocity runaways: the
// estimator follows the prediction exactly (d_pred == 0), so a velocity that
// leaves the physical range is not corrected anywhere downstream -- every frame
// is then issued at ~18 m/s and the trajectory explodes (measured: 1141 m path
// against a 36 m reference, 348 jumps > 1 m). A position bound cannot help there
// because the constant-velocity fallback re-uses the runaway velocity.
// The reference trajectory moves 36 m in 118 s (0.3 m/s average), so
// ORB3_PRED_MAX_VEL defaults to 3.0 m/s -- an order of magnitude of headroom.
cv::Mat Tracking::BoundPredictedVelocity(cv::Mat Vwb2)
{
    static const bool on = []() {
        const char *e = getenv("ORB3_PRED_VEL_BOUND");
        return (e == nullptr) ? 0 : std::atoi(e);   // OFF: see PLAN_IESKF.md 1.16
    }();
    static const double max_vel = []() {
        const char *e = getenv("ORB3_PRED_MAX_VEL");
        return (e == nullptr) ? 3.0 : std::atof(e);
    }();
    if (!on || max_vel <= 0.0 || Vwb2.empty() || Vwb2.rows != 3) return Vwb2;
    if (cv::norm(Vwb2) <= max_vel) return Vwb2;

    ++mnVelGuardTrips;
    // fall back to the previous velocity if it is itself plausible, else hold
    const cv::Mat Vprev = mLastFrame.mVw;
    if (!Vprev.empty() && Vprev.rows == 3 && cv::norm(Vprev) <= max_vel)
        return Vprev.clone();
    return cv::Mat(3, 1, CV_32F, cv::Scalar(0));
}

cv::Mat Tracking::BoundPredictedPosition(const cv::Mat &twb_pred)
{
    static const bool on = []() {
        const char *e = getenv("ORB3_PRED_BOUND");
        return (e == nullptr) ? 0 : std::atoi(e);   // OFF: see PLAN_IESKF.md 1.16
    }();
    static const double max_step = []() {
        const char *e = getenv("ORB3_PRED_MAX_STEP");
        return (e == nullptr) ? 0.35 : std::atof(e);
    }();
    mPredStep = -1.0;
    // Record the prediction step regardless of whether the bound is active:
    // it is the diagnostic that identified the runaway.
    cv::Mat Rprev, t_prev;
    if (!twb_pred.empty() && twb_pred.rows == 3 && ImuPoseFromTcw(mLastFrame, Rprev, t_prev))
        mPredStep = cv::norm(twb_pred - t_prev);
    if (!on || twb_pred.empty() || twb_pred.rows != 3) return twb_pred;
    if (mLastFrame.mTcw.empty() || mPredStep < 0.0) return twb_pred;
    if (mPredStep <= max_step) return twb_pred;

    const double dt = mCurrentFrame.mTimeStamp - mLastFrame.mTimeStamp;
    cv::Mat t_fb = t_prev.clone();
    if (dt > 1e-4 && dt < 0.5 && mLastFrame.mVw.rows == 3)
        t_fb = t_prev + mLastFrame.mVw * static_cast<float>(dt);
    ++mnPredGuardTrips;
    return t_fb;
}

bool Tracking::PredictStateIMU()
{
    if(!mCurrentFrame.mpPrevFrame)
    {
        Verbose::PrintMess("No last frame", Verbose::VERBOSITY_NORMAL);
        return false;
    }

    if(mbMapUpdated && mpLastKeyFrame)
    {
        // ---- predict from the PREVIOUS FRAME, not from the last keyframe ------
        // Both the FAST-LIVO2 comparison and our own measurements point at this:
        // FAST-LIVO2 propagates the *corrected* state every IMU sample, while this
        // branch extrapolated from mpLastKeyFrame with that keyframe's bias for a
        // whole t12. Consequences measured here:
        //   * d_pred ~ 0.02 m -- the pose faithfully follows the prediction, there
        //     is no feedback to correct it;
        //   * the accelerometer bias moved 0.160 -> 1.650 m/s^2 in one frame,
        //     because a keyframe's bias is an OUTPUT of the back-end BA while the
        //     front-end used it as an INPUT;
        //   * anchor teleports of 12.574 m produced pose jumps of 12.578 m.
        // Using mLastFrame instead makes the prediction a one-frame extrapolation
        // (t12 = 0.1 s on this sequence) with the bias of the immediately previous
        // frame, which is the same model the non-updated branch already used.
        // ORB3_PRED_FROM_FRAME=0 restores the keyframe-anchored extrapolation.
        static const bool pred_from_frame = []() {
            const char *e = getenv("ORB3_PRED_FROM_FRAME");
            return (e == nullptr) ? 0 : std::atoi(e);   // OFF: 3/3 crashes when on
        }();
        cv::Mat twb1, Rwb1, Vwb1;
        float t12 = 0.f;
        IMU::Preintegrated *pPre = nullptr;
        IMU::Bias bias_pred;
        if (pred_from_frame && !mLastFrame.mTcw.empty())
        {
            twb1 = mLastFrame.GetImuPosition();
            Rwb1 = mLastFrame.GetImuRotation();
            Vwb1 = mLastFrame.mVw;
            bias_pred = mLastFrame.mImuBias;
            pPre = mCurrentFrame.mpImuPreintegratedFrame;
            t12 = (float)(mCurrentFrame.mTimeStamp - mLastFrame.mTimeStamp);
        }
        else
        {
            twb1 = mpLastKeyFrame->GetImuPosition();
            Rwb1 = mpLastKeyFrame->GetImuRotation();
            Vwb1 = mpLastKeyFrame->GetVelocity();
            bias_pred = mpLastKeyFrame->GetImuBias();
            pPre = mpImuPreintegratedFromLastKF;
            t12 = pPre->dT;
        }

        // [F10 NULL-PREINTEGRATION] `t12 = pPre->dT` above dereferences pPre without
        // checking it, exactly like the mpImuPreintegratedFromLastKF deref in
        // PreintegrateIMU() (which also only PRINTS "does not exist" and then uses
        // it). dT is the FIRST member of IMU::Preintegrated, so a null pPre faults
        // at address 0 -- and that is the crash signature:
        //     [CRASH-HANDLER] signal 11 at addr (nil)
        //     Tracking::PredictStateIMU() + 0x2de
        //     Tracking::TrackWithMotionModel() + 0x7f8
        //     Tracking::Track() + 0x2bbe
        // Reproduced by the PNP-RESOLVE arm (log_ab_pnp_on_2.txt), which re-routes the
        // state machine into this branch. Both sources are checked: in the
        // pred_from_frame branch pPre is mCurrentFrame.mpImuPreintegratedFrame, in the
        // default branch it is mpImuPreintegratedFromLastKF -- either can be null.
        if(!pPre)
        {
            static long nNoPre = 0;
            if(++nNoPre % 50 == 1)
                cout << "[F10 NULL-PREINTEGRATION] frame " << mCurrentFrame.mnId
                     << ": no preintegration available ("
                     << (pred_from_frame ? "mpImuPreintegratedFrame" : "mpImuPreintegratedFromLastKF")
                     << " is null) -> skipping the IMU prediction (" << nNoPre << "x)" << endl;
            return false;
        }
        if (Vwb1.empty() || Vwb1.rows != 3) Vwb1 = cv::Mat(3, 1, CV_32F, cv::Scalar(0));

        // [F5a NaN-ANCHOR] twb2 = twb1 + Vwb1*t12 + ... so a NON-FINITE anchor state
        // turns this frame's IMU pose into NaN in one multiplication. The dimension
        // check above does not catch that, and neither does BoundPredictedVelocity
        // (it is off by default, and `cv::norm(NaN) <= max` is false, so NaN slips
        // through anyway). This is the path that ends as "|d_anchor|=-nan" + SIGSEGV:
        // FullInertialBA writes NaN VELOCITIES (no finiteness check there either) while
        // the poses stay finite, so no pose-based guard fires.
        {
            const bool ok_anchor = !twb1.empty() && cv::checkRange(twb1)
                                && !Rwb1.empty() && cv::checkRange(Rwb1)
                                && !Vwb1.empty() && cv::checkRange(Vwb1);
            if (!ok_anchor)
            {
                static bool reported = false;
                if (!reported)
                {
                    reported = true;
                    cout << "[F5a NaN-ANCHOR] frame " << mCurrentFrame.mnId
                         << " kf " << (mpLastKeyFrame ? (long)mpLastKeyFrame->mnId : -1)
                         << ": anchor pose/velocity is non-finite -> skipping the IMU prediction"
                         << endl;
                }
                return false;
            }
        }

        const cv::Mat Gz = (cv::Mat_<float>(3,1) << 0,0,-IMU::GRAVITY_VALUE);
        cv::Mat Rwb2 = IMU::NormalizeRotation(Rwb1 * pPre->GetDeltaRotation(bias_pred));
        cv::Mat twb2 = twb1 + Vwb1 * t12 + 0.5f * t12 * t12 * Gz + Rwb1 * pPre->GetDeltaPosition(bias_pred);
        cv::Mat Vwb2 = Vwb1 + t12 * Gz + Rwb1 * pPre->GetDeltaVelocity(bias_pred);
        mPredBranch = pred_from_frame ? "frame" : "kf";
        mPredKfId = pred_from_frame ? -1 : mpLastKeyFrame->mnId;
        mPredT12 = t12;
        mCurrentFrame.SetImuPoseVelocity(Rwb2,twb2,Vwb2);
        mCurrentFrame.mPredRwb = Rwb2.clone();
        mCurrentFrame.mPredtwb = twb2.clone();
        mCurrentFrame.mPredVwb = Vwb2.clone();
        mCurrentFrame.mImuBias = mpLastKeyFrame->GetImuBias();
        mCurrentFrame.mPredBias = mCurrentFrame.mImuBias;
        return true;
    }
    else if(!mbMapUpdated)
    {
        const cv::Mat twb1 = mLastFrame.GetImuPosition();
        const cv::Mat Rwb1 = mLastFrame.GetImuRotation();
        const cv::Mat Vwb1 = mLastFrame.mVw;
        const cv::Mat Gz = (cv::Mat_<float>(3,1) << 0,0,-IMU::GRAVITY_VALUE);
        const float t12 = mCurrentFrame.mpImuPreintegratedFrame->dT;

        // [F5a NaN-ANCHOR] same guard as in the map-updated branch: the previous
        // frame's state must be finite or the prediction is NaN by construction.
        if (twb1.empty() || !cv::checkRange(twb1) ||
            Rwb1.empty() || !cv::checkRange(Rwb1) ||
            Vwb1.empty() || !cv::checkRange(Vwb1))
        {
            static bool reported2 = false;
            if (!reported2)
            {
                reported2 = true;
                cout << "[F5a NaN-ANCHOR] frame " << mCurrentFrame.mnId
                     << ": previous frame pose/velocity is non-finite -> skipping the IMU prediction"
                     << endl;
            }
            return false;
        }

        cv::Mat Rwb2 = IMU::NormalizeRotation(Rwb1*mCurrentFrame.mpImuPreintegratedFrame->GetDeltaRotation(mLastFrame.mImuBias));
        cv::Mat twb2 = twb1 + Vwb1*t12 + 0.5f*t12*t12*Gz+ Rwb1*mCurrentFrame.mpImuPreintegratedFrame->GetDeltaPosition(mLastFrame.mImuBias);
        cv::Mat Vwb2 = Vwb1 + t12*Gz + Rwb1*mCurrentFrame.mpImuPreintegratedFrame->GetDeltaVelocity(mLastFrame.mImuBias);
        Vwb2 = BoundPredictedVelocity(Vwb2);
        mPredBranch = "frame"; mPredKfId = -1; mPredT12 = t12;
        twb2 = BoundPredictedPosition(twb2);

        mCurrentFrame.SetImuPoseVelocity(Rwb2,twb2,Vwb2);
        mCurrentFrame.mPredRwb = Rwb2.clone();
        mCurrentFrame.mPredtwb = twb2.clone();
        mCurrentFrame.mPredVwb = Vwb2.clone();
        mCurrentFrame.mImuBias =mLastFrame.mImuBias;
        mCurrentFrame.mPredBias = mCurrentFrame.mImuBias;
        return true;
    }
    else
        cout << "not IMU prediction!!" << endl;

    return false;
}


void Tracking::ComputeGyroBias(const vector<Frame*> &vpFs, float &bwx,  float &bwy, float &bwz)
{
    const int N = vpFs.size();
    vector<float> vbx;
    vbx.reserve(N);
    vector<float> vby;
    vby.reserve(N);
    vector<float> vbz;
    vbz.reserve(N);

    cv::Mat H = cv::Mat::zeros(3,3,CV_32F);
    cv::Mat grad  = cv::Mat::zeros(3,1,CV_32F);
    for(int i=1;i<N;i++)
    {
        Frame* pF2 = vpFs[i];
        Frame* pF1 = vpFs[i-1];
        cv::Mat VisionR = pF1->GetImuRotation().t()*pF2->GetImuRotation();
        cv::Mat JRg = pF2->mpImuPreintegratedFrame->JRg;
        cv::Mat E = pF2->mpImuPreintegratedFrame->GetUpdatedDeltaRotation().t()*VisionR;
        cv::Mat e = IMU::LogSO3(E);
        assert(fabs(pF2->mTimeStamp-pF1->mTimeStamp-pF2->mpImuPreintegratedFrame->dT)<0.01);

        cv::Mat J = -IMU::InverseRightJacobianSO3(e)*E.t()*JRg;
        grad += J.t()*e;
        H += J.t()*J;
    }

    cv::Mat bg = -H.inv(cv::DECOMP_SVD)*grad;
    bwx = bg.at<float>(0);
    bwy = bg.at<float>(1);
    bwz = bg.at<float>(2);

    for(int i=1;i<N;i++)
    {
        Frame* pF = vpFs[i];
        pF->mImuBias.bwx = bwx;
        pF->mImuBias.bwy = bwy;
        pF->mImuBias.bwz = bwz;
        pF->mpImuPreintegratedFrame->SetNewBias(pF->mImuBias);
        pF->mpImuPreintegratedFrame->Reintegrate();
    }
}

void Tracking::ComputeVelocitiesAccBias(const vector<Frame*> &vpFs, float &bax,  float &bay, float &baz)
{
    const int N = vpFs.size();
    const int nVar = 3*N +3; // 3 velocities/frame + acc bias
    const int nEqs = 6*(N-1);

    cv::Mat J(nEqs,nVar,CV_32F,cv::Scalar(0));
    cv::Mat e(nEqs,1,CV_32F,cv::Scalar(0));
    cv::Mat g = (cv::Mat_<float>(3,1)<<0,0,-IMU::GRAVITY_VALUE);

    for(int i=0;i<N-1;i++)
    {
        Frame* pF2 = vpFs[i+1];
        Frame* pF1 = vpFs[i];
        cv::Mat twb1 = pF1->GetImuPosition();
        cv::Mat twb2 = pF2->GetImuPosition();
        cv::Mat Rwb1 = pF1->GetImuRotation();
        cv::Mat dP12 = pF2->mpImuPreintegratedFrame->GetUpdatedDeltaPosition();
        cv::Mat dV12 = pF2->mpImuPreintegratedFrame->GetUpdatedDeltaVelocity();
        cv::Mat JP12 = pF2->mpImuPreintegratedFrame->JPa;
        cv::Mat JV12 = pF2->mpImuPreintegratedFrame->JVa;
        float t12 = pF2->mpImuPreintegratedFrame->dT;
        // Position p2=p1+v1*t+0.5*g*t^2+R1*dP12
        J.rowRange(6*i,6*i+3).colRange(3*i,3*i+3) += cv::Mat::eye(3,3,CV_32F)*t12;
        J.rowRange(6*i,6*i+3).colRange(3*N,3*N+3) += Rwb1*JP12;
        e.rowRange(6*i,6*i+3) = twb2-twb1-0.5f*g*t12*t12-Rwb1*dP12;
        // Velocity v2=v1+g*t+R1*dV12
        J.rowRange(6*i+3,6*i+6).colRange(3*i,3*i+3) += -cv::Mat::eye(3,3,CV_32F);
        J.rowRange(6*i+3,6*i+6).colRange(3*(i+1),3*(i+1)+3) += cv::Mat::eye(3,3,CV_32F);
        J.rowRange(6*i+3,6*i+6).colRange(3*N,3*N+3) -= Rwb1*JV12;
        e.rowRange(6*i+3,6*i+6) = g*t12+Rwb1*dV12;
    }

    cv::Mat H = J.t()*J;
    cv::Mat B = J.t()*e;
    cv::Mat x(nVar,1,CV_32F);
    cv::solve(H,B,x);

    bax = x.at<float>(3*N);
    bay = x.at<float>(3*N+1);
    baz = x.at<float>(3*N+2);

    for(int i=0;i<N;i++)
    {
        Frame* pF = vpFs[i];
        x.rowRange(3*i,3*i+3).copyTo(pF->mVw);
        if(i>0)
        {
            pF->mImuBias.bax = bax;
            pF->mImuBias.bay = bay;
            pF->mImuBias.baz = baz;
            pF->mpImuPreintegratedFrame->SetNewBias(pF->mImuBias);
        }
    }
}

void Tracking::ResetFrameIMU()
{
    mnFrameAtLastResetImu = mCurrentFrame.mnId;   // jump attribution anchor

    // TODO To implement...
}


void Tracking::SetInitialImuState(const std::vector<double> &gravity_dir,
                                 const std::vector<double> &bg,
                                 const std::vector<double> &ba)
{
    mvGdirInit = Eigen::Vector3d(gravity_dir[0], gravity_dir[1], gravity_dir[2]).normalized();
    mBgInit = Eigen::Vector3d(bg[0], bg[1], bg[2]);
    mBaInit = Eigen::Vector3d(ba[0], ba[1], ba[2]);
    mbHasImuPreinit = true;
    // hand the measured gravity to the local mapper right away: the inertial
    // initialization runs in the LocalMapping thread and must see it before it
    // estimates the map orientation
    if(mpLocalMapper) mpLocalMapper->SetInitialGravity(mvGdirInit);
    std::cout << "[IMU-PREINIT] tracker received: g_dir=" << mvGdirInit.transpose()
              << " bg=" << mBgInit.transpose() << std::endl;
}

IMU::Bias Tracking::InitialBias()
{
    if(!mbHasImuPreinit) return IMU::Bias();
    return IMU::Bias(mBaInit.x(), mBaInit.y(), mBaInit.z(),
                     mBgInit.x(), mBgInit.y(), mBgInit.z());
}

// ---------------------------------------------------------------------------
//  LiDAR front-end: independent local map + feature residuals (F1, diagnostics)
// ---------------------------------------------------------------------------
void Tracking::SetLidarFrame(const std::vector<float> &xyz, const std::vector<int> &lines,
                            const std::vector<float> &depth_pts)
{
    mCurDepthPts = depth_pts;
    mCurLidarPts.clear();
    mCurLidarLines.clear();
    if (xyz.size() < 9 || xyz.size() % 3 != 0) { mbHasLidarFrame = false; return; }
    const size_t n = xyz.size() / 3;
    mCurLidarPts.resize(n);
    for (size_t i = 0; i < n; ++i)
        mCurLidarPts[i] = Eigen::Vector3f(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
    if (lines.size() == n) mCurLidarLines = lines;
    else                  mCurLidarLines.assign(n, 0);
    mCurLidarPtsd.resize(mCurLidarPts.size());
    for (size_t i = 0; i < mCurLidarPts.size(); ++i)
        mCurLidarPtsd[i] = mCurLidarPts[i].cast<double>();
    mbHasLidarFrame = true;
}

// ---------------------------------------------------------------------------
//  Visual-independent pose: register the current sweep against the LiDAR local
//  map. The map lives in the visual world frame (it is built from visual poses),
//  so the returned T_wb is directly comparable with Frame::GetImuPose().
// ---------------------------------------------------------------------------
Tracking::LidarObs Tracking::LidarRegistration(const Eigen::Matrix4d &Twb_pred)
{
    LidarObs out;
    out.Twb = Twb_pred;
    if (!mbHasLidarFrame || mCurLidarPtsd.size() < 200 || !mpLidarMap) return out;
    if (mpLidarMap->voxelCount() < 400) return out;

    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    const LidarMap::AlignResult ar =
        mpLidarMap->align(mCurLidarPtsd, Twb_pred.block<3, 3>(0, 0),
                          Twb_pred.block<3, 1>(0, 3), 5, 0.08, 600, 6);
    out.n_corr = ar.n_corr;
    out.n_iters = ar.n_iters;
    out.rms = ar.rms;
    out.ok = ar.ok && ar.R.allFinite() && ar.t.allFinite();
    out.Twb.block<3, 3>(0, 0) = ar.R;
    out.Twb.block<3, 1>(0, 3) = ar.t;
    out.dt_ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli> >(
                    std::chrono::steady_clock::now() - t0).count();

    // --- degeneracy-aware part -------------------------------------------
    // xi is expressed with a left/world perturbation [omega, v]; only the
    // directions with a non-negligible eigenvalue carry real information.
    if (out.ok)
    {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6> > es(ar.H);
        Eigen::Matrix<double, 6, 1> xi = Eigen::Matrix<double, 6, 1>::Zero();
        const Eigen::Matrix3d dR = ar.R * Twb_pred.block<3, 3>(0, 0).transpose();
        const Eigen::Vector3d dt = ar.t - Twb_pred.block<3, 1>(0, 3);
        const double th = std::acos(std::max(-1.0, std::min(1.0, (dR.trace() - 1.0) * 0.5)));
        if (th > 1e-9)
        {
            const double sn = 2.0 * std::sin(th);
            xi.head<3>() = Eigen::Vector3d(dR(2, 1) - dR(1, 2), dR(0, 2) - dR(2, 0),
                                           dR(1, 0) - dR(0, 1)) * (th / sn);
        }
        xi.tail<3>() = dt;
        out.xi_raw = xi.norm();
        out.cond = ar.cond;

        Eigen::Matrix<double, 6, 1> xi_safe = Eigen::Matrix<double, 6, 1>::Zero();
        if (es.info() == Eigen::Success)
        {
            const double lmax = es.eigenvalues()(5);
            const double thresh = std::max(1e-9, 1e-3 * lmax);
            for (int k = 0; k < 6; ++k)
            {
                if (es.eigenvalues()(k) < thresh) continue;
                const Eigen::Matrix<double, 6, 1> e = es.eigenvectors().col(k);
                xi_safe += e * e.dot(xi);
                ++out.n_strong;
            }
        }
        else
        {
            xi_safe = xi;
            out.n_strong = 6;
        }
        out.xi_kept = xi_safe.norm();
        Eigen::Matrix3d dRs = Eigen::Matrix3d::Identity();
        const double ts = xi_safe.head<3>().norm();
        if (ts > 1e-12)
            dRs = Eigen::AngleAxisd(ts, xi_safe.head<3>() / ts).toRotationMatrix();
        out.Twb_safe = Eigen::Matrix4d::Identity();
        out.Twb_safe.block<3, 3>(0, 0) = dRs * Twb_pred.block<3, 3>(0, 0);
        out.Twb_safe.block<3, 1>(0, 3) = dRs * Twb_pred.block<3, 1>(0, 3) + xi_safe.tail<3>();
    }
    return out;
}

// Diagnostic (ORB3_LIDAR_ALIGN_DIAG=1): how close is the LiDAR-only pose to the
// visual pose, and can the registration recover from a deliberately offset
// initial guess? The latter is the basin of attraction the recovery logic needs.
void Tracking::DiagnoseLidarAlign()
{
    static const char *env = getenv("ORB3_LIDAR_ALIGN_DIAG");
    if (!env || atoi(env) == 0) return;
    if (mCurrentFrame.mTcw.empty() || !mbHasLidarFrame) return;

    const cv::Mat Twb_cv = mCurrentFrame.GetImuPose();
    if (Twb_cv.empty()) return;
    Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 3; ++i)
    {
        Twb(i, 3) = Twb_cv.at<float>(i, 3);
        for (int j = 0; j < 3; ++j) Twb(i, j) = Twb_cv.at<float>(i, j);
    }

    auto dpose = [](const Eigen::Matrix4d &A, const Eigen::Matrix4d &B, double &dp, double &dth) {
        dp = (A.block<3, 1>(0, 3) - B.block<3, 1>(0, 3)).norm();
        const Eigen::Matrix3d dRr = A.block<3, 3>(0, 0) * B.block<3, 3>(0, 0).transpose();
        const double c = std::max(-1.0, std::min(1.0, (dRr.trace() - 1.0) * 0.5));
        dth = std::acos(c) * 180.0 / M_PI;
    };

    // (b) basin of attraction: perturb the state, can the registration recover it?
    static double pert = -1.0;
    if (pert < 0.0) { const char *e = getenv("ORB3_LIDAR_ALIGN_PERT"); pert = e ? atof(e) : 0.20; }
    Eigen::Matrix4d T0 = Twb;
    T0.block<3, 1>(0, 3) += Eigen::Vector3d(pert, 0.4 * pert, 0.0);
    T0.block<3, 3>(0, 0) = Eigen::AngleAxisd(3.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix()
                           * T0.block<3, 3>(0, 0);
    const LidarObs b = LidarRegistration(T0);

    double dp_a = -1, dth_a = -1, dp_b = -1, dth_b = -1;
    if (mLidarObs.ok) dpose(mLidarObs.Twb, Twb, dp_a, dth_a);
    if (b.ok) dpose(b.Twb, Twb, dp_b, dth_b);

    static int cnt = 0;
    if (++cnt % 20 != 1) return;
    std::cout << "[ LiDAR-ICP ] frame " << mnLidarFrameId
              << "  state-vs-reg: ok=" << (mLidarObs.ok ? 1 : 0) << " corr=" << mLidarObs.n_corr
              << " rms=" << std::fixed << std::setprecision(4) << mLidarObs.rms
              << " d=" << std::setprecision(3) << dp_a << " m/" << std::setprecision(2) << dth_a << " deg"
              << "  perturbed(" << std::setprecision(2) << pert << " m,3deg): ok=" << b.ok
              << " corr=" << b.n_corr << " rms=" << std::setprecision(4) << b.rms
              << " err=" << std::setprecision(3) << dp_b << " m/" << std::setprecision(2) << dth_b << " deg"
              << "  t=" << std::setprecision(1) << mLidarObs.dt_ms + b.dt_ms << " ms" << std::endl;
}

// ---------------------------------------------------------------------------
//  LiDAR-aided monocular initialization (F1.5)
//  Projects the deskewed sweep into the camera and fills Frame::mvDepth with
//  metric depths sampled at the *undistorted* keypoints.
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
//  LVI-SAM style per-feature depth association:
//    1. depth cloud already de-duplicated per angular cell (node side)
//    2. feature ray -> unit direction, gather the cell neighbourhood
//    3. take the 3 closest by angle, require the 3rd to be within 5 bins
//    4. fit a plane through the 3 points and intersect the feature ray with it
//  Unlike a median over an image window this cannot pick up a background surface
//  hidden behind the foreground (the de-duplication removed it already).
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
//  Depth association for a NON-repetitive (Livox) scan by ray casting into the
//  accumulated LiDAR voxel map. Single-sweep angular binning fails here because
//  the petals leave most angular cells empty, so neighbouring points often belong
//  to different surfaces.
// ---------------------------------------------------------------------------
// Tracking-independent depth check: a correctly estimated depth puts the
// back-projected feature exactly on a surface of the LiDAR map, so the residual
// to the locally fitted plane must be centimetre level. This does NOT depend on
// the visual matches (unlike DEPTH-CHK, which is contaminated by them).
void Tracking::DiagnoseDepthQuality()
{
    static const char *env = getenv("ORB3_DEPTH_QUALITY");
    if (!env || atoi(env) == 0) return;
    if (!mpLidarMap || mCurrentFrame.mTcw.empty()) return;
    if (mCurrentFrame.mvDepth.size() != (size_t)mCurrentFrame.N) return;

    const Eigen::Matrix3d Rcw = Converter::toMatrix3d(mCurrentFrame.mTcw.rowRange(0, 3).colRange(0, 3));
    const Eigen::Vector3d tcw = Converter::toVector3d(mCurrentFrame.mTcw.rowRange(0, 3).col(3));
    std::vector<float> res;
    for (int i = 0; i < mCurrentFrame.N; ++i)
    {
        const float z = mCurrentFrame.mvDepth[i];
        if (!(z > 0.f)) continue;
        const cv::Point3f ray = mCurrentFrame.mpCamera->unproject(mCurrentFrame.mvKeysUn[i].pt);
        const Eigen::Vector3d Pc(ray.x * z, ray.y * z, z);
        const Eigen::Vector3d Pw = Rcw.transpose() * (Pc - tcw);
        LidarMap::Plane pl;
        if (!mpLidarMap->queryPlane(Pw, pl)) continue;
        res.push_back((float)pl.residual);
    }
    if (res.empty()) { std::cout << "[ DEPTH-Q ] no samples" << std::endl; return; }
    std::sort(res.begin(), res.end());
    int good = 0;
    for (float r : res) if (r < 0.10f) ++good;
    std::cout << "[ DEPTH-Q ] mode=" << (getenv("ORB3_DEPTH_MODE") ? getenv("ORB3_DEPTH_MODE") : "grid")
              << " sel=" << (getenv("ORB3_DEPTH_SEL") ? getenv("ORB3_DEPTH_SEL") : "median")
              << "  n=" << res.size()
              << "  median=" << std::fixed << std::setprecision(3) << res[res.size() / 2]
              << " m  p90=" << res[(int)(0.9 * res.size())]
              << " m  frac<0.10m=" << std::setprecision(0) << 100.0 * good / res.size() << "%"
              << std::endl;
}

int Tracking::FillLidarDepthRaycast()
{
    const int N = mCurrentFrame.N;
    mvDepthRay.assign(N, -1.f);
    if (!mpLidarMap || mpLidarMap->voxelCount() < 400) return 0;
    if (mCurrentFrame.mTcw.empty() || !mCurrentFrame.mpCamera) return 0;
    if (mCurrentFrame.mTcw.rows != 4) return 0;

    const Eigen::Matrix3d Rcw = Converter::toMatrix3d(mCurrentFrame.mTcw.rowRange(0, 3).colRange(0, 3));
    const Eigen::Vector3d tcw = Converter::toVector3d(mCurrentFrame.mTcw.rowRange(0, 3).col(3));
    const Eigen::Vector3d Ow = -Rcw.transpose() * tcw;      // camera centre in the map
    const Eigen::Matrix3d Rwc = Rcw.transpose();

    int n_valid = 0;
    for (int i = 0; i < N && i < (int)mCurrentFrame.mvKeysUn.size(); ++i)
    {
        const cv::Point3f ray = mCurrentFrame.mpCamera->unproject(mCurrentFrame.mvKeysUn[i].pt);
        const Eigen::Vector3d dc = Eigen::Vector3d(ray.x, ray.y, 1.0).normalized();
        const Eigen::Vector3d dw = Rwc * dc;
        double t_hit = 0.0;
        if (!mpLidarMap->raycast(Ow, dw, 30.0, 0.25, 0.12, t_hit)) continue;
        if (!(t_hit > 0.3)) continue;
        mvDepthRay[i] = (float)(t_hit * dc.z());   // camera z
        ++n_valid;
    }
    if (getenv("ORB3_DEPTH_QUALITY")) DiagnoseDepthQuality();
    if (getenv("ORB3_VISDEPTH_DEBUG"))
        std::cout << "RAYCAST-DEPTH: valid=" << n_valid << "/" << N
                  << " vox=" << mpLidarMap->voxelCount() << std::endl;
    return n_valid;
}

int Tracking::FillLidarDepthLVI()
{
    const int N = mCurrentFrame.N;
    if ((int)mCurrentFrame.mvDepth.size() != N) mCurrentFrame.mvDepth.assign(N, -1.f);
    else std::fill(mCurrentFrame.mvDepth.begin(), mCurrentFrame.mvDepth.end(), -1.f);
    if (mCurDepthPts.size() < 40 || !mCurrentFrame.mpCamera)
    {
        if (getenv("ORB3_VISDEPTH_DEBUG"))
            std::cout << "LVI-DEPTH: skip, depth_pts=" << mCurDepthPts.size() << std::endl;
        return 0;
    }
    if (mCurrentFrame.mImuCalib.Tcb.empty()) return 0;

    // body -> camera
    Eigen::Matrix3d Rcb;
    Eigen::Vector3d tcb;
    for (int r = 0; r < 3; ++r)
    {
        tcb(r) = mCurrentFrame.mImuCalib.Tcb.at<float>(r, 3);
        for (int c = 0; c < 3; ++c) Rcb(r, c) = mCurrentFrame.mImuCalib.Tcb.at<float>(r, c);
    }
    // points in camera frame, binned by azimuth/elevation (1 deg)
    const int NB = 720, NBE = 200;
    struct Cell { std::vector<Eigen::Vector3d> d; };          // unit dir * range
    static std::vector<Cell> cells;
    if ((int)cells.size() < NB * NBE) cells.assign(NB * NBE, Cell());
    else { for (auto &c : cells) c.d.clear(); }

    const int np = (int)mCurDepthPts.size() / 4;
    for (int i = 0; i < np; ++i)
    {
        const Eigen::Vector3d pb(mCurDepthPts[4 * i], mCurDepthPts[4 * i + 1],
                                 mCurDepthPts[4 * i + 2]);
        const Eigen::Vector3d pc = Rcb * pb + tcb;
        if (!(pc.z() > 0.2)) continue;
        const int az = (int)std::floor(std::atan2(pc.y(), pc.x()) * 180.0 / M_PI) + 180;
        const int el = (int)std::floor(std::atan2(pc.z(), std::hypot(pc.x(), pc.y())) * 180.0 / M_PI) + 90;
        if (az < 0 || az >= NB || el < 0 || el >= NBE) continue;
        cells[el * NB + az].d.push_back(pc);
    }

    const double sin_th2 = std::pow(std::sin(5.0 * M_PI / 180.0), 2);  // ~5 deg
    int n_valid = 0, n_few = 0, n_ang = 0, n_geo = 0, n_cells = 0, n_pts_ok = 0;
    for (size_t c = 0; c < cells.size(); ++c) if (!cells[c].d.empty()) ++n_cells;
    for (int i = 0; i < N && i < (int)mCurrentFrame.mvKeysUn.size(); ++i)
    {
        const cv::Point3f ray = mCurrentFrame.mpCamera->unproject(mCurrentFrame.mvKeysUn[i].pt);
        const Eigen::Vector3d dv(ray.x, ray.y, 1.0);
        const Eigen::Vector3d dir = dv.normalized();
        const int az = (int)std::floor(std::atan2(dir.y(), dir.x()) * 180.0 / M_PI) + 180;
        const int el = (int)std::floor(std::atan2(dir.z(), std::hypot(dir.x(), dir.y())) * 180.0 / M_PI) + 90;
        if (az < 0 || az >= NB || el < 0 || el >= NBE) continue;

        // gather 3x3 cell neighbourhood, keep the 3 smallest angles
        std::vector<std::pair<double, Eigen::Vector3d> > cand;
        // LVI-SAM searches the 3 nearest neighbours globally (kd-tree); with a
        // grid we widen the ring instead, otherwise the density inside +/-1 deg
        // is too low to ever get 3 candidates.
        for (int dz = -5; dz <= 5; ++dz)
            for (int dy = -5; dy <= 5; ++dy)
                for (int dx = -5; dx <= 5; ++dx)
                {
                    const int a = az + dx, e = el + dy;
                    if (a < 0 || a >= NB || e < 0 || e >= NBE) continue;
                    for (const Eigen::Vector3d &p : cells[e * NB + a].d)
                    {
                        const double c = dir.dot(p.normalized());
                        if (!(c > 0.5)) continue;
                        cand.push_back(std::make_pair(1.0 - c, p));
                    }
                }
        if (cand.size() < 3) { ++n_few; continue; }
        std::sort(cand.begin(), cand.end(),
                  [](const std::pair<double, Eigen::Vector3d> &A,
                     const std::pair<double, Eigen::Vector3d> &B) { return A.first < B.first; });
        if (cand[2].first > sin_th2) { ++n_ang; continue; }   // all 3 within ~5 deg

        // Pick a *spread* triplet: nearest, then two more that are at least 1.5 deg
        // away from the ones already chosen. Three points along the same ray give a
        // plane that is parallel to the ray (n . dir ~ 0) and the intersection blows
        // up -- that was why every feature failed the first time.
        std::vector<Eigen::Vector3d> trip;
        trip.push_back(cand[0].second);
        for (int k = 1; k < (int)cand.size() && (int)trip.size() < 3; ++k)
        {
            const Eigen::Vector3d dk = cand[k].second.normalized();
            bool ok = true;
            for (const Eigen::Vector3d &q : trip)
                if (dk.dot(q.normalized()) > std::cos(1.5 * M_PI / 180.0)) { ok = false; break; }
            if (ok) trip.push_back(cand[k].second);
        }
        if ((int)trip.size() < 3) { ++n_geo; continue; }

        const Eigen::Vector3d A = trip[0], B = trip[1], C = trip[2];
        {
            const double rA = A.norm(), rB = B.norm(), rC = C.norm();
            const double rmax = std::max(rA, std::max(rB, rC));
            const double rmin = std::min(rA, std::min(rB, rC));
            if (rmax - rmin > 0.15 * rmax) { ++n_geo; continue; }   // mixed surfaces
        }
        const Eigen::Vector3d n = (B - A).cross(C - A);
        const double nn = n.norm();
        if (nn < 1e-12) { ++n_geo; continue; }
        const Eigen::Vector3d nrm = n / nn;
        const double den = nrm.dot(dir);
        // A 4th neighbour must agree with the fitted plane, otherwise the triplet
        // came from different surfaces (Livox has no regular rings, so this check
        // is essential -- three points alone always define *some* plane).
        double plane_rms = 0.0;
        {
            int used = 0;
            double sse = 0.0;
            const double r0 = A.norm();
            for (int k = 3; k < (int)cand.size() && used < 2; ++k)
            {
                const Eigen::Vector3d &Q = cand[k].second;
                if (std::fabs(Q.norm() - r0) > 0.15 * r0) continue;
                const double e = nrm.dot(Q - A);
                sse += e * e;
                ++used;
            }
            if (used >= 1)
            {
                plane_rms = std::sqrt(sse / used);
                if (plane_rms > 0.10 * r0) { ++n_geo; continue; }
            }
        }
        double depth_z = -1.0;
        if (std::fabs(den) > 0.20)                      // well conditioned: ray-plane
        {
            const double t = nrm.dot(A) / den;
            if (t > 0.2 && t < 60.0) depth_z = (float)(dir * t).z();
        }
        if (depth_z <= 0.2)                             // fallback: nearest neighbour
            depth_z = cand[0].second.z();   // nearest neighbour, camera z
        if (!(depth_z > 0.2)) { ++n_geo; continue; }
        mCurrentFrame.mvDepth[i] = (float)depth_z;
        ++n_valid;
    }
    if (getenv("ORB3_VISDEPTH_DEBUG"))
        std::cout << "LVI-DEPTH: depth_pts=" << np << " valid=" << n_valid
                  << "/" << N << " keysUn=" << mCurrentFrame.mvKeysUn.size()
                  << " cells=" << n_cells << " few=" << n_few << " ang=" << n_ang
                  << " geo=" << n_geo << std::endl;
    return n_valid;
}

int Tracking::FillLidarDepth()
{
    // Depth association: image-window median (validated method). The LVI-SAM
    // angular-cell and voxel-raycast variants are kept below but unused -- on a
    // non-repetitive Livox scan neither agreed with the map better than this one.
    (void)0;

    const int N = mCurrentFrame.N;
    if ((int)mCurrentFrame.mvDepth.size() != N)
        mCurrentFrame.mvDepth.assign(N, -1.f);
    else
        std::fill(mCurrentFrame.mvDepth.begin(), mCurrentFrame.mvDepth.end(), -1.f);

    if (!mbHasLidarFrame || mCurLidarPts.empty()) return 0;
    if (!mCurrentFrame.mpCamera) return 0;
    if (mCurrentFrame.mImuCalib.Tcb.empty()) return 0;

    // body -> camera
    const cv::Mat Tcb = mCurrentFrame.mImuCalib.Tcb;   // body -> camera
    Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
    Eigen::Vector3f t = Eigen::Vector3f::Zero();
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) R(r, c) = Tcb.at<float>(r, c);
        t(r) = Tcb.at<float>(r, 3);
    }
    // NOTE: the sweep handed over by SetLidarFrame is already expressed in the
    // IMU/body frame *at the image time*, and the image is the observation of the
    // same instant, so the body->camera transform alone is enough here. Composing
    // the world pose would be a mistake (it moves the sweep with the state, which
    // is exactly what we want to measure, not assume).
    // ---- RGB-D style sparse depth image -------------------------------------
    // The image itself is a min-z splat (a pixel keeps the closest surface). The
    // per-keypoint sampling rule defaults to the fixed 11x11 window median
    // (cross-surface rejection at 35%); the min-z + progressive-fill variant is
    // still available via ORB3_DEPTH_SEL=grid. The depth is used to *create*
    // visual map points instead of triangulating them; no depth residual is added.
    int W = 8, H = 8;
    for (const cv::KeyPoint &kp : mCurrentFrame.mvKeysUn)
    {
        W = std::max(W, (int)lroundf(kp.pt.x) + 4);
        H = std::max(H, (int)lroundf(kp.pt.y) + 4);
    }
    cv::Mat depth_img = cv::Mat::zeros(H, W, CV_32F);
    // Depth source = the *accumulated* LiDAR voxel map (FAST-LIVO2 style), not a
    // single sweep: it is an order of magnitude denser, so most keypoints get a
    // depth and the values are mutually consistent.
    int n_map_pts = 0;
    static const char *dsrc = getenv("ORB3_DEPTH_SRC");
    const bool use_map_src = dsrc && std::string(dsrc) == "map";
    if (use_map_src && mpLidarMap && mpLidarMap->voxelCount() >= 400 && !mCurrentFrame.mTcw.empty())
    {
        const Eigen::Matrix3d Rcw = Converter::toMatrix3d(mCurrentFrame.mTcw.rowRange(0, 3).colRange(0, 3));
        const Eigen::Vector3d tcw = Converter::toVector3d(mCurrentFrame.mTcw.rowRange(0, 3).col(3));
        const Eigen::Vector3d Ow = -Rcw.transpose() * tcw;
        std::vector<Eigen::Vector3d> wpts;
        mpLidarMap->exportPointsNear(Ow, 35.0, wpts);
        n_map_pts = (int)wpts.size();
        for (const Eigen::Vector3d &Pw : wpts)
        {
            const Eigen::Vector3d Pc = Rcw * Pw + tcw;
            if (!(Pc.z() > 0.3) || Pc.z() > 60.0) continue;
            const cv::Point2f uv = mCurrentFrame.mpCamera->project(cv::Point3f(Pc.x(), Pc.y(), Pc.z()));
            const int u = (int)lroundf(uv.x), v = (int)lroundf(uv.y);
            if (u < 0 || v < 0 || u >= W || v >= H) continue;
            float &d = depth_img.at<float>(v, u);
            if (d <= 0.f || (float)Pc.z() < d) d = (float)Pc.z();
        }
    }
    else
    {
        for (size_t i = 0; i < mCurLidarPts.size(); ++i)      // fallback: single sweep
        {
            const Eigen::Vector3f pc = R * mCurLidarPts[i] + t;
            if (!(pc.z() > 0.3f) || pc.z() > 80.f) continue;
            const cv::Point2f uv = mCurrentFrame.mpCamera->project(cv::Point3f(pc.x(), pc.y(), pc.z()));
            const int u = (int)lroundf(uv.x), v = (int)lroundf(uv.y);
            if (u < 0 || v < 0 || u >= W || v >= H) continue;
            float &d = depth_img.at<float>(v, u);
            if (d <= 0.f || pc.z() < d) d = pc.z();
        }
    }

    int n_valid = 0;
    for (int i = 0; i < N && i < (int)mCurrentFrame.mvKeysUn.size(); ++i)
    {
        const cv::Point2f &pt = mCurrentFrame.mvKeysUn[i].pt;
        const int u0 = (int)lroundf(pt.x), v0 = (int)lroundf(pt.y);
        static const char *sel_env = getenv("ORB3_DEPTH_SEL");
        // DEFAULT: fixed 11x11 window median (the rule used before the grid /
        // min-z variant was added). ORB3_DEPTH_SEL=grid selects that variant.
        const bool sel_median = !(sel_env && std::string(sel_env) == "grid");
        if (sel_median)                      // fixed 11x11 window median
        {
            std::vector<float> zs;
            for (int dv = -5; dv <= 5; ++dv)
                for (int du = -5; du <= 5; ++du)
                {
                    const int u = u0 + du, v = v0 + dv;
                    if (u < 0 || v < 0 || u >= W || v >= H) continue;
                    const float d = depth_img.at<float>(v, u);
                    if (d > 0.f) zs.push_back(d);
                }
            if (zs.size() < 2) continue;
            std::sort(zs.begin(), zs.end());
            const float zmed = zs[zs.size() / 2];
            if (zs.back() - zs.front() > 0.35f * zmed) continue;
            mCurrentFrame.mvDepth[i] = zmed;
            ++n_valid;
            continue;
        }
        float z_best = -1.f;
        float z_min = 1e9f, z_max = -1.f;
        int n_near = 0;
        for (int rad = 1; rad <= 5 && z_best < 0.f; ++rad)
        {
            z_min = 1e9f; z_max = -1.f; n_near = 0;
            for (int dv = -rad; dv <= rad; ++dv)
                for (int du = -rad; du <= rad; ++du)
                {
                    const int u = u0 + du, v = v0 + dv;
                    if (u < 0 || v < 0 || u >= W || v >= H) continue;
                    const float d = depth_img.at<float>(v, u);
                    if (!(d > 0.f)) continue;
                    ++n_near;
                    z_min = std::min(z_min, d);
                    z_max = std::max(z_max, d);
                }
            if (n_near < 1) continue;
            // FAST-LIVO2: a depth discontinuity in the window makes the value
            // unreliable -> widen once more, then give up
            if (z_max - z_min > 0.5f && rad < 5) continue;
            if (z_max - z_min > 0.5f) break;
            z_best = z_min;                              // frontmost surface
        }
        if (!(z_best > 0.f)) continue;
        // FAST-LIVO2 checks the depth discontinuity per patch pixel; require the
        // front-most surface to be consistent over a 7x7 patch
        {
            float pmin = 1e9f, pmax = -1.f;
            for (int dv = -3; dv <= 3; ++dv)
                for (int du = -3; du <= 3; ++du)
                {
                    const int u = u0 + du, v = v0 + dv;
                    if (u < 0 || v < 0 || u >= W || v >= H) continue;
                    const float d = depth_img.at<float>(v, u);
                    if (!(d > 0.f)) continue;
                    pmin = std::min(pmin, d); pmax = std::max(pmax, d);
                }
            if (use_map_src && pmax > 0.f && pmax - pmin > 0.5f) continue;
        }
        mCurrentFrame.mvDepth[i] = z_best;
        ++n_valid;
    }
    // ---- hybrid: raycast + single-sweep consistency -------------------------
    // raycast against the accumulated map is accurate (median 5 cm) but its value
    // moves as the map is updated; the single-sweep value is coarser but stable
    // frame to frame. Keep the raycast value only where both agree.
    if (mpLidarMap && mpLidarMap->voxelCount() >= 400 && !mCurrentFrame.mTcw.empty())
    {
        const int n_sweep = n_valid;
        const int n_ray = FillLidarDepthRaycast();
        int n_agree = 0, n_ray_only = 0, n_dis = 0;
        for (int i = 0; i < N && i < (int)mvDepthRay.size(); ++i)
        {
            const float zs = mCurrentFrame.mvDepth[i];
            const float zr = mvDepthRay[i];
            if (!(zr > 0.f)) continue;
            if (!(zs > 0.f)) { mCurrentFrame.mvDepth[i] = zr; ++n_ray_only; continue; }
            const float th = std::max(0.20f, 0.15f * zs);
            if (std::fabs(zr - zs) <= th) { mCurrentFrame.mvDepth[i] = zr; ++n_agree; }
            else ++n_dis;
        }
        n_valid = n_agree + n_ray_only + (n_sweep > 0 ? 1 : 0);
        if (getenv("ORB3_VISDEPTH_VERBOSE"))
            std::cout << "DEPTH-MERGE: sweep=" << n_sweep << " ray=" << n_ray
                      << " agree=" << n_agree << " ray_only=" << n_ray_only
                      << " disagree=" << n_dis << std::endl;
    }
    if (getenv("ORB3_DEPTH_QUALITY")) DiagnoseDepthQuality();
    return n_valid;
}

// Robust scale between the triangulated two-view map (arbitrary scale) and the
// metric LiDAR depth of the initial keyframe: s such that s*z_triang ~= z_lidar.
int Tracking::EstimateScaleFromLidar(const std::vector<int> &vMatches,
                                    const std::vector<cv::Point3f> &vP3D,
                                    const std::vector<float> &vDepthIni,
                                    double &sOut, double &spreadOut)
{
    sOut = -1.0;
    spreadOut = -1.0;
    std::vector<double> vS;
    const size_t n = std::min(vMatches.size(), std::min(vP3D.size(), vDepthIni.size()));
    for (size_t i = 0; i < n; ++i) {
        if (vMatches[i] < 0) continue;
        const float zt = vP3D[i].z;
        const float zl = vDepthIni[i];
        if (!(zt > 0.01f) || !(zl > 0.f)) continue;
        vS.push_back(double(zl) / double(zt));
    }
    if (vS.size() < 8) return (int)vS.size();

    std::vector<double> v1(vS);
    std::sort(v1.begin(), v1.end());
    const double med0 = v1[v1.size() / 2];
    if (!(med0 > 0.0)) return 0;
    std::vector<double> vIn;
    for (double s : vS)
        if (std::fabs(s / med0 - 1.0) < 0.5) vIn.push_back(s);
    if (vIn.size() < 8) return (int)vIn.size();
    std::sort(vIn.begin(), vIn.end());
    sOut = vIn[vIn.size() / 2];
    std::vector<double> vDev;
    for (double s : vIn) vDev.push_back(std::fabs(s / sOut - 1.0));
    std::sort(vDev.begin(), vDev.end());
    spreadOut = vDev[vDev.size() / 2];
    return (int)vIn.size();
}

// ---------------------------------------------------------------------------
//  The body pose a frame's LiDAR work is evaluated at.
// ---------------------------------------------------------------------------
// Frame::GetImuPose() is derived from mTcw, so it only exists once the visual
// pose does. Every LiDAR-side function used to gate on `!mTcw.empty()` and bail
// out, which killed the whole LiDAR channel exactly in the situations it exists
// for: monocular initialisation (no map yet) and a visual failure. The
// registration, however, produces a body pose in the *same* world frame (the
// LiDAR map is built from these same poses), so it can stand in.
cv::Mat Tracking::StateTwb()
{
    if (!mCurrentFrame.mTcw.empty())
        return mCurrentFrame.GetImuPose();
    return mbLidarTwbValid ? mLidarTwb : cv::Mat();
}

// ---------------------------------------------------------------------------
//  Optimise one frame from the LiDAR base, with whatever associations survive.
// ---------------------------------------------------------------------------
// The user-facing policy of the monocular architecture: the LiDAR registration is
// the initial value and the only standing observation, so a weak visual frame is
// not a failure. The frame keeps the LiDAR pose and is optimised with exactly the
// residuals that exist -- the LiDAR point-to-plane edges always, the surviving
// reprojection edges when there are any. Nothing is re-initialised and no world
// frame is replaced; the map itself keeps growing, so the next frames have visual
// points to re-associate as soon as the camera looks at mapped structure again.
void Tracking::OptimizeFrameFromLidarBase()
{
    if (mCurrentFrame.mTcw.empty()) return;

    // LiDAR edges for this frame, evaluated at the current (LiDAR) pose.
    PrepareLidarConstraints();

    // Re-associate against the local map from the LiDAR pose. SearchLocalPoints()
    // is a pure projection test, so with a correct pose it can only recover points
    // the visual pose optimisation would have missed.
    UpdateLocalMap();
    SearchLocalPoints();

    int n_in = 0;
    for (int i = 0; i < mCurrentFrame.N; ++i)
        if (mCurrentFrame.mvpMapPoints[i] && !mCurrentFrame.mvbOutlier[i]) ++n_in;
    mnMatchesInliers = n_in;
    ++mnWeakFrames;

    // ---- is an optimisation even meaningful here? --------------------------
    // A pose optimisation with almost no residuals is not neutral: measured
    // (results/mono_cam, before these guards) a frame with inl=0 and a handful of
    // outlier associations produced a 5654 m step, and the mean-free spike then
    // contaminated every later frame that shares the keyframe. So the LiDAR pose
    // is kept unchanged unless the problem is actually constrained:
    //   * the optimiser needs its LiDAR edges (its own gate is >= 20),
    //   * at least a few surviving reprojection matches must exist,
    // and the result is checked against a physical step bound, because this
    // sequence never moves more than ~15 cm per frame even for LiDAR alone
    // (FAST-LIVO2 LIO-only 8.01 cm, our lidar_only 10.79-14.41 cm).
    static const int min_inl = []() {
        const char *e = getenv("ORB3_LIDAR_WEAK_MIN_INL");
        return (e == nullptr) ? 5 : std::atoi(e);
    }();
    static const double max_dx = []() {
        const char *e = getenv("ORB3_LIDAR_WEAK_MAXDX");
        return (e == nullptr) ? 0.30 : std::atof(e);
    }();
    if (n_in < min_inl || mCurrentFrame.mvLidarConstraints.size() < 20)
    {
        if (mnWeakFrames % 25 == 1)
            std::cout << "[ LiDAR-POSE ] frame " << mCurrentFrame.mnId
                      << " keeps the LiDAR pose unchanged (inl=" << n_in
                      << " lidar_edges=" << mCurrentFrame.mvLidarConstraints.size()
                      << "): not enough residuals to optimise" << std::endl;
        return;
    }

    const cv::Mat Tcw_before = mCurrentFrame.mTcw.clone();
    Optimizer::PoseOptimization(&mCurrentFrame);

    const cv::Mat d = mCurrentFrame.mTcw.rowRange(0, 3).col(3) - Tcw_before.rowRange(0, 3).col(3);
    const double step = cv::norm(d);
    if (!(step <= max_dx))
    {
        mCurrentFrame.SetPose(Tcw_before);   // implausible: keep the LiDAR pose
        mnMatchesInliers = n_in;
        if (mnWeakFrames % 25 == 1)
            std::cout << "[ LiDAR-POSE ] frame " << mCurrentFrame.mnId
                      << " rejected a " << std::fixed << std::setprecision(3) << step
                      << " m correction from the weak optimisation (limit " << max_dx
                      << " m), LiDAR pose kept" << std::endl;
        return;
    }

    if (mnWeakFrames % 25 == 1)
        std::cout << "[ LiDAR-POSE ] frame " << mCurrentFrame.mnId
                  << " optimised from the LiDAR base: inl=" << mnMatchesInliers
                  << " lidar_edges=" << mCurrentFrame.mvLidarConstraints.size()
                  << " moved=" << std::fixed << std::setprecision(3) << step
                  << " m (weak frames=" << mnWeakFrames << ")" << std::endl;
}

// Keep a body pose available when vision has none.
//
// Bootstrapping: the first sweep has no pose at all, so it defines the world
// frame of the LiDAR map (identity). Every later frame registers its sweep in
// UpdateLidarMapAndDiagnose() and that registration *result* becomes the next
// frame's seed, so the seed is only ever one frame old (measured LiDAR step on
// this sequence: median 2.8 cm, max 14.4 cm -- far inside the 0.08 m ICP cost
// band and the 6-iteration basin) while the stored pose is always a fresh
// registration result.
//
// Restricted to non-inertial runs by the caller: SetImuPoseVelocity() also
// writes mVw, and mVelocity is derived from consecutive mTcw, so injecting a
// pose would change the VIO state machine. The imu_monocular baseline must stay
// bit-identical.
void Tracking::SeedPoseFromLidarOnly()
{
    if (!mbHasLidarFrame || mCurLidarPts.empty()) return;

    if (!mbLidarTwbValid)
    {
        mLidarTwb = cv::Mat::eye(4, 4, CV_32F);
        mbLidarTwbValid = true;
        std::cout << "[ LiDAR-POSE ] frame " << mCurrentFrame.mnId
                  << " no pose yet: LiDAR map bootstrapped at the origin" << std::endl;
    }

    // ---- one LIO step for THIS frame --------------------------------------
    // The stored pose is the *previous* frame's registration result, so handing it
    // to the current frame would make the initial value one frame stale (3-14 cm
    // on this sequence, more under rotation). Registering this frame's own sweep
    // against the map, starting from that pose, is what makes "the initial value
    // of every state comes from the LiDAR" literally true.
    // Failure is not fatal: the previous pose is kept (the map will simply be
    // re-evaluated at the end of the frame, and the visual side still refines).
    Eigen::Matrix4d seed = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 3; ++i)
    {
        seed(i, 3) = mLidarTwb.at<float>(i, 3);
        for (int j = 0; j < 3; ++j) seed(i, j) = mLidarTwb.at<float>(i, j);
    }
    if (mpLidarMap && mpLidarMap->voxelCount() >= 400)
    {
        const LidarObs obs = LidarRegistration(seed);
        if (obs.ok && obs.Twb.allFinite())
        {
            mLidarTwb = Converter::toCvMat(obs.Twb);
            ++mnLidarPoseInitOk;
        }
        else
        {
            ++mnLidarPoseInitFail;
        }
    }

    const cv::Mat Rwb = mLidarTwb.rowRange(0, 3).colRange(0, 3);
    const cv::Mat twb = mLidarTwb.rowRange(0, 3).col(3);
    // mVw is read only by the inertial estimators, none of which run here, and
    // this pose carries no velocity estimate: zero is the honest value.
    mCurrentFrame.SetImuPoseVelocity(Rwb, twb, cv::Mat::zeros(3, 1, CV_32F));
    mbPoseFromLidarThisFrame = true;
    AppendPoseTrace("lidarPose");

    if (++mnLidarPoseSeeds % 100 == 1)
        std::cout << "[ LiDAR-POSE ] frame " << mCurrentFrame.mnId
                  << " pose from the LiDAR channel: t=" << std::fixed
                  << std::setprecision(3) << twb.at<float>(0) << ","
                  << twb.at<float>(1) << "," << twb.at<float>(2)
                  << " m  reg_ok/fail=" << mnLidarPoseInitOk << "/" << mnLidarPoseInitFail
                  << "  seeds=" << mnLidarPoseSeeds << std::endl;
}

// Called right before TrackLocalMap(): extract features from this frame's sweep,
// query the LiDAR local map with the *current* (pre-optimisation) pose and hand
// the resulting constraints to the front-end pose optimisation.
void Tracking::PrepareLidarConstraints()
{
    mCurrentFrame.mvLidarConstraints.clear();
    mCurLidarFeats.clear();
    if (!mbHasLidarFrame || mCurLidarPts.empty()) return;
    // The visual pose may not exist yet (monocular initialisation) or may have
    // just failed. The LiDAR channel has its own pose, so the constraints are
    // still produced -- otherwise the whole LiDAR side is dead exactly when it is
    // needed most. ORB3_LIDAR_OWN_POSE=0 restores the old bail-out.
    static const bool lidar_own_pose = []() {
        const char *e = getenv("ORB3_LIDAR_OWN_POSE");
        return (e == nullptr) ? 1 : std::atoi(e);
    }();
    if (mCurrentFrame.mTcw.empty() && !(lidar_own_pose && mbLidarTwbValid)) return;
    // V-d: depth of the visual features from the same sweep, evaluated at the
    // current predicted pose. This is OPT-IN: with both consumers disabled
    // (ORB3_VISDEPTH_EDGES / ORB3_VISDEPTH_POINTS, both default 0) the association
    // would only cost per-frame time and would silently populate Frame::mvDepth in
    // a monocular run -- which originally is all -1 -- so skip it entirely.
    static const bool visdepth_needed = []() {
        const char *e1 = getenv("ORB3_VISDEPTH_EDGES");
        const char *e2 = getenv("ORB3_VISDEPTH_POINTS");
        return (e1 != nullptr && atoi(e1) != 0) || (e2 != nullptr && atoi(e2) != 0);
    }();
    if (visdepth_needed)
    {
        const int n_depth = FillLidarDepth();
        if (getenv("ORB3_VISDEPTH_VERBOSE"))
            std::cout << "VISDEPTH fill (pre-opt): " << n_depth << "/" << mCurrentFrame.N << std::endl;
    }
    if (!mpLidarMap) mpLidarMap = new LidarMap(0.3, 24);

    int n_lines = 0;
    for (int l : mCurLidarLines) n_lines = std::max(n_lines, l + 1);
    if (n_lines <= 0) n_lines = 1;
    LidarFeatureExtractor::Options fopt;
    LidarFeatureExtractor::extract(mCurLidarPts, mCurLidarLines, n_lines, mCurLidarFeats, fopt);
    if (mCurLidarFeats.empty()) return;
    // the features are needed by the map update even before the map has content
    if (mpLidarMap->size() < 500) return;

    const cv::Mat Twb = StateTwb();
    if (Twb.empty()) return;
    Eigen::Matrix3d Rwb;
    Eigen::Vector3d twb;
    for (int i = 0; i < 3; ++i)
    {
        twb(i) = Twb.at<float>(i, 3);
        for (int j = 0; j < 3; ++j) Rwb(i, j) = Twb.at<float>(i, j);
    }

    mCurrentFrame.mvLidarConstraints.reserve(mCurLidarFeats.size());
    for (const LidarFeature &f : mCurLidarFeats)
    {
        const Eigen::Vector3d pw = Rwb * f.p.cast<double>() + twb;
        if (f.type == LIDAR_SURF)
        {
            LidarMap::Plane pl;
            if (!mpLidarMap->queryPlane(pw, pl)) continue;
            if (pl.residual > 0.15) continue;
            LidarConstraint c;
            c.p_body = f.p.cast<double>();
            c.n_or_d = pl.normal;
            c.q = pl.point;
            c.type = 0;
            c.sigma2 = pl.sigma2;
            c.lm_id = pl.lm_id;
            c.src = 0;
            mCurrentFrame.mvLidarConstraints.push_back(c);
        }
        else
        {
            LidarMap::Line ln;
            if (!mpLidarMap->queryLine(pw, ln)) continue;
            if (ln.residual > 0.25) continue;
            LidarConstraint c;
            c.p_body = f.p.cast<double>();
            c.n_or_d = ln.direction;
            c.q = ln.point;
            c.type = 1;
            c.sigma2 = ln.sigma2;
            c.lm_id = ln.lm_id;
            c.src = 0;
            mCurrentFrame.mvLidarConstraints.push_back(c);
        }
    }

    // ---- dense ("direct") point-to-plane constraints -----------------------
    // FAST-LIVO2 does not classify LiDAR points into surface/corner features: it
    // turns *every* downsampled point into a point-to-plane residual against the
    // voxel plane map (voxel_map.cpp: BuildResidualListOMP -> build_single_residual,
    // gated by range_dis <= radius_k*plane.radius_ and dis < sigma_num*sqrt(sigma_l)).
    // The feature path above yields only ~180-260 edges on this sequence, and that
    // count is the binding constraint exactly on the frames where the visual
    // channel is also weak -- which are the frames that jump. Adding the dense set
    // gives the pose optimisation an order of magnitude more independent geometric
    // residuals, so a bad visual fit cannot out-vote the LiDAR.
    //   ORB3_LIDAR_DENSE=0        disable
    //   ORB3_LIDAR_DENSE_STRIDE   take every Nth deskewed point (default 8)
    //   ORB3_LIDAR_DENSE_MAX      hard cap on added edges (default 800)
    static const bool dense_on = []() {
        const char *e = getenv("ORB3_LIDAR_DENSE");
        return (e == nullptr) ? 1 : std::atoi(e);
    }();
    static const int dense_stride = []() {
        const char *e = getenv("ORB3_LIDAR_DENSE_STRIDE");
        return (e == nullptr) ? 8 : std::atoi(e);
    }();
    static const int dense_max = []() {
        const char *e = getenv("ORB3_LIDAR_DENSE_MAX");
        return (e == nullptr) ? 800 : std::atoi(e);
    }();
    static int dense_report = 0;
    int n_dense = 0;
    if (dense_on && dense_stride > 0 && mpLidarMap && !mCurLidarPtsd.empty())
    {
        for (size_t i = 0; i < mCurLidarPtsd.size() && n_dense < dense_max; i += (size_t)dense_stride)
        {
            const Eigen::Vector3d &pb = mCurLidarPtsd[i];
            const Eigen::Vector3d pw = Rwb * pb + twb;
            LidarMap::Plane pl;
            if (!mpLidarMap->queryPlane(pw, pl)) continue;
            if (pl.residual > 0.12) continue;        // tighter than the feature path
            LidarConstraint c;
            c.p_body = pb;
            c.n_or_d = pl.normal;
            c.q = pl.point;
            c.type = 0;
            c.sigma2 = pl.sigma2;
            c.lm_id = pl.lm_id;
            c.src = 0;
            mCurrentFrame.mvLidarConstraints.push_back(c);
            ++n_dense;
        }
        if (++dense_report % 100 == 1)
            std::cout << "[ LiDAR-DENSE ] feat=" << mCurLidarFeats.size()
                      << " dense=" << n_dense
                      << " total=" << mCurrentFrame.mvLidarConstraints.size() << std::endl;
    }
}

// Called at the end of Track(): score the (now optimised) pose against the map,
// then insert this sweep so that the map grows with trustworthy poses only.
void Tracking::UpdateLidarMapAndDiagnose()
{
    if (!mbHasLidarFrame || mCurLidarFeats.empty()) return;
    if (mCurrentFrame.mTcw.empty() && !mbLidarTwbValid) return;
    if (!mpLidarMap) mpLidarMap = new LidarMap(0.3, 24);

    // ------------------------------------------------------------------
    // The state. There is exactly one: the pose ORB-SLAM3 maintains for this
    // frame. Both the visual and the LiDAR map are built from it. When the
    // visual pose does not exist yet (monocular initialisation) the LiDAR
    // channel's own pose takes its place -- see StateTwb().
    // ------------------------------------------------------------------
    const cv::Mat Twb_cv = StateTwb();
    if (Twb_cv.empty()) return;
    Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 3; ++i)
    {
        Twb(i, 3) = Twb_cv.at<float>(i, 3);
        for (int j = 0; j < 3; ++j) Twb(i, j) = Twb_cv.at<float>(i, j);
    }
    if (!Twb.allFinite()) return;
    ++mnLidarFrameId;

    // ---------------------------------------------------------------
    // The LiDAR map is a product of the *same* state, so it has to follow any
    // global transform ORB-SLAM3 applies to its own map (gravity alignment and
    // scale refinement do exactly that: p' = s*R*p + t).
    // ---------------------------------------------------------------
    {
        Map *pMap = mpAtlas->GetCurrentMap();
        if (pMap && pMap->mnGlobalTransformCount != mnLidarGlobalTransformsApplied &&
            !pMap->mGlobalTransformR.empty())
        {
            Eigen::Matrix3d Rg;
            Eigen::Vector3d tg;
            for (int i = 0; i < 3; ++i)
            {
                tg(i) = pMap->mGlobalTransformT.at<float>(i, 0);
                for (int j = 0; j < 3; ++j) Rg(i, j) = pMap->mGlobalTransformR.at<float>(i, j);
            }
            mpLidarMap->transform(Rg, tg, pMap->mGlobalTransformS);
            mnLidarGlobalTransformsApplied = pMap->mnGlobalTransformCount;
            mnFrameAtLastGtf = mCurrentFrame.mnId;
            std::cout << "[ LiDAR-MAP ] followed a global map transform (s="
                      << pMap->mGlobalTransformS << "), voxels="
                      << mpLidarMap->voxelCount() << std::endl;
        }
    }

    const bool vis_ok = (mState == OK) && (mnMatchesInliers > 30);
    // In a non-inertial run nothing ever calls Atlas::SetImuInitialized(), so this
    // gate stays false for the whole run and fit_ok below can never be true: the
    // LiDAR map would never grow, the registration would have nothing to align
    // to, and the channel would be inert -- which is exactly the monocular
    // architecture it is supposed to carry. The gate's purpose (do not build the
    // map from a pose whose scale is not settled yet) does not apply here: the
    // LiDAR-side body pose is metric by construction.
    const bool imu_ready = mpAtlas->isInertial()
                               ? mpAtlas->GetCurrentMap()->isImuInitialized()
                               : true;
    const bool has_map = (mpLidarMap->voxelCount() >= 400);

    // ------------------------------------------------------------------
    // Observation 2: register the sweep against the LiDAR local map, starting
    // from the state itself. No second odometry, no frame bridge.
    // ------------------------------------------------------------------
    mLidarObs = LidarObs();
    mLidarObs.Twb = Twb;
    if (has_map)
    {
        mLidarObs = LidarRegistration(Twb);
        if (mLidarObs.ok) { ++mnLidarIcpOk; mfLidarIcpRms = mLidarObs.rms; mnLidarFailStreak = 0; }
        else              { ++mnLidarIcpFail; ++mnLidarFailStreak; }
    }

    // The registration is a body pose in the same world frame as
    // Frame::GetImuPose() (see LidarRegistration's contract: the map is built
    // from these same poses), so it can stand in wherever the visual pose does
    // not exist. Only a *successful* registration is adopted -- on failure Twb is
    // just the seed handed back, and adopting it would make the channel feed on
    // its own prediction.
    if (mLidarObs.ok)
    {
        mLidarTwb = Converter::toCvMat(mLidarObs.Twb);
        mbLidarTwbValid = true;
    }

    // agreement between the two observations for the same state
    double dp_reg = -1.0, dth_reg = -1.0;
    if (mLidarObs.ok)
    {
        dp_reg = (mLidarObs.Twb.block<3, 1>(0, 3) - Twb.block<3, 1>(0, 3)).norm();
        const Eigen::Matrix3d dR = mLidarObs.Twb.block<3, 3>(0, 0) * Twb.block<3, 3>(0, 0).transpose();
        const double c = std::max(-1.0, std::min(1.0, (dR.trace() - 1.0) * 0.5));
        dth_reg = std::acos(c) * 180.0 / M_PI;
    }

    const Eigen::Matrix3d Rwb = Twb.block<3, 3>(0, 0);
    const Eigen::Vector3d twb = Twb.block<3, 1>(0, 3);

    // ---- map insertion pose ----------------------------------------------
    // The state is shared: one pose, optimised by the visual reprojection edges
    // and the LiDAR point-to-plane edges together, and the map is built from it.
    // That does not mean the *insertion* pose should be the state. The
    // registration reports where this sweep actually sits relative to the map,
    // and it disagrees with the state by |dstate| -- measured 7-9 cm, i.e.
    // 23-30 % of the 0.3 m voxel leaf. Inserting at the state stamps that
    // disagreement into the map on every frame, degrading exactly the k-NN
    // plane fits the next registration builds its residuals from. The LiDAR
    // channel then votes with dirty inputs and loses the arbitration to vision,
    // which is how a fused front-end ends up worse than LiDAR odometry alone.
    // ORB3_LIDAR_INSERT_REG=1 inserts at the registration pose instead.
    // A/B (3 runs per arm, ATE s=1): insert-at-state 0.162/0.144/0.487 (median
    // 0.162, ICP 55-87 %) vs insert-at-registration 0.098/catastrophic/0.732
    // (median 0.732). The best single run of the whole project came out of the
    // registration arm (0.098 m, 0 resets, ICP 95 %), but the arm also produced a
    // 1661 m blow-up, so it is NOT enabled by default until the variance is
    // understood. Default 0 = insert at the tracked state.
    static const bool insert_at_registration = []() {
        const char *e = getenv("ORB3_LIDAR_INSERT_REG");
        return (e == nullptr) ? 0 : std::atoi(e);
    }();
    Eigen::Matrix3d R_ins = Rwb;
    Eigen::Vector3d t_ins = twb;
    if (insert_at_registration && mLidarObs.ok)
    {
        R_ins = mLidarObs.Twb.block<3, 3>(0, 0);
        t_ins = mLidarObs.Twb.block<3, 1>(0, 3);
    }
    mfLidarInsertOffset = (t_ins - twb).norm();

    double dp = -1.0;
    if (mfHavePrevLidarPose) dp = (twb - mfPrevLidarTwb).norm();
    mfPrevLidarTwb = twb;
    mfHavePrevLidarPose = true;

    int n_surf = 0, n_corner = 0, n_surf_ok = 0, n_corner_ok = 0;
    double sum_surf = 0.0, sum_corner = 0.0;
    std::vector<Eigen::Vector3d> world_pts;
    world_pts.reserve(mCurLidarPts.size());
    for (const Eigen::Vector3f &p : mCurLidarPts)
        world_pts.push_back(R_ins * p.cast<double>() + t_ins);

    for (const LidarFeature &f : mCurLidarFeats)
    {
        const Eigen::Vector3d pw = Rwb * f.p.cast<double>() + twb;
        if (f.type == LIDAR_SURF)
        {
            ++n_surf;
            LidarMap::Plane pl;
            if (mpLidarMap->queryPlane(pw, pl)) { ++n_surf_ok; sum_surf += pl.residual; }
        }
        else
        {
            ++n_corner;
            LidarMap::Line ln;
            if (mpLidarMap->queryLine(pw, ln)) { ++n_corner_ok; sum_corner += ln.residual; }
        }
    }
    const double rms_surf = n_surf_ok ? sum_surf / n_surf_ok : 0.0;
    const double rms_corner = n_corner_ok ? sum_corner / n_corner_ok : 0.0;

    // ------------------------------------------------------------------
    // Map maintenance. THE GATE IS THE MAP'S OWN, NOT THE VISUAL INLIER COUNT.
    // ------------------------------------------------------------------
    // FAST-LIVO2 inserts every scan unconditionally (LIVMapper.cpp:581
    // UpdateVoxelMap) because its state is always the IMU+LiDAR fusion and its
    // covariance carries the "how much to trust this" information. Here the
    // strongest thing we can certify is the pose we are inserting at, so the
    // gate is a *per-frame plausibility* check on that pose -- never a running
    // confidence.
    //
    // The old gate keyed on `mnMatchesInliers > 100`, which is a visual-only
    // quantity, and that is what made a visual collapse unrecoverable:
    // TrackLocalMap reports success down to ~10 inliers, so mState stayed OK
    // while the visual pose was worthless; insertion then stayed OFF, prune()
    // aged the voxels out, the registration had nothing left to align to, and
    // the map never came back. Measured (results/ab_insert_reg/ins1/r2): the map
    // froze at frame 101 (map=341305/33267, unchanged for the remaining 976
    // frames), ICP 7 %, path 1661 m. With the old gate a run that fell into that
    // dead zone could only end in 1-677 jumps > 1 m.
    //
    // Plausibility bound: FAST-LIVO2 running LiDAR-only on this very sequence
    // never moves more than 8.01 cm between frames (results: 33.16 m path,
    // 0 jumps, 1.4 cm ATE), so a step above 35 cm means THIS frame's pose is
    // wrong. Skipping such a frame costs one frame and cannot freeze the map --
    // the next plausible frame inserts again.
    // ORB3_LIDAR_INSERT_ALWAYS=0 restores the old inlier-gated policy for A/B.
    static const bool insert_always = []() {
        const char *e = getenv("ORB3_LIDAR_INSERT_ALWAYS");
        return (e == nullptr) ? 1 : std::atoi(e);
    }();
    const bool ramp_up = (mpLidarMap->voxelCount() < 30000);
    const bool pose_plausible = (dp < 0.0) || (dp < 0.35);
    bool fit_ok;
    if (insert_always)
    {
        fit_ok = imu_ready && pose_plausible;
    }
    else
    {
        if (ramp_up)
            fit_ok = imu_ready && (vis_ok || mLidarObs.ok || !has_map);
        else
            fit_ok = imu_ready && mLidarObs.ok && (mLidarObs.rms < 0.06) &&
                     (n_surf_ok >= 40) && pose_plausible;
        if (!fit_ok && imu_ready && mnLidarFailStreak > 30 &&
            (mState == OK) && (mnMatchesInliers > 100))
            fit_ok = true;
    }
    if (fit_ok)
    {
        mpLidarMap->insert(world_pts, mnLidarFrameId);
        ++mnLidarInsertOk;
    }
    else
    {
        ++mnLidarInsertSkip;
    }
    // Age-prune only a map that is actually being refreshed; otherwise the sliding
    // window deletes exactly the data the registration needs to recover.
    if (mnLidarFrameId % 10 == 0 && fit_ok)
        mpLidarMap->prune(twb, 60.0, mnLidarFrameId, 300);

    // ------------------------------------------------------------------
    // Depth-consistency diagnostic: how well does the LiDAR depth at a visual
    // feature agree with the depth of the (already triangulated) map point?
    // This isolates "the depth measurement is biased" from "the depth edges are
    // wired wrong" before trusting any depth residual.
    // ------------------------------------------------------------------
    // Diagnostics only (ORB3_DEPTH_QUALITY=1). Off by default: with no depth
    // consumer enabled there is nothing to report, and the [ DEPTH-AGE ] line used
    // to print on every single frame and flood the log.
    static const bool depth_diag_on = []() {
        const char *e = getenv("ORB3_DEPTH_QUALITY");
        return e != nullptr && atoi(e) != 0;
    }();
    if (depth_diag_on)
    {
        static double msum = 0.0, asum = 0.0;
        static int n_dz = 0, n_frames = 0;
        std::vector<float> vdz, vdz_nn;
        // dz bucketed by the AGE of the map point (frames since its reference KF).
        // If the visual structure drifts, dz grows with age; if the LiDAR depth is
        // biased, all buckets look the same.
        static std::vector<std::vector<float> > vb(5);
        for (int k = 0; k < 5; ++k) vb[k].clear();
        const cv::Mat Rcw_cv = mCurrentFrame.mTcw.rowRange(0, 3).colRange(0, 3);
        const cv::Mat tcw_cv = mCurrentFrame.mTcw.rowRange(0, 3).col(3);
        for (int i = 0; i < mCurrentFrame.N; ++i)
        {
            MapPoint *pMP = mCurrentFrame.mvpMapPoints[i];
            if (!pMP || mCurrentFrame.mvbOutlier[i]) continue;
            if (i >= (int)mCurrentFrame.mvDepth.size()) break;
            const float zl = mCurrentFrame.mvDepth[i];
            if (!(zl > 0.f)) continue;
            if (pMP->Observations() < 2) continue;
            const cv::Mat Pw = pMP->GetWorldPos();
            if (Pw.empty()) continue;
            const float zc = Rcw_cv.at<float>(2, 0) * Pw.at<float>(0) +
                             Rcw_cv.at<float>(2, 1) * Pw.at<float>(1) +
                             Rcw_cv.at<float>(2, 2) * Pw.at<float>(2) + tcw_cv.at<float>(2);
            if (zc <= 0.f) continue;
            vdz.push_back(zl - zc);
            if (pMP->GetReferenceKeyFrame())
            {
                const int age = (int)mCurrentFrame.mnId -
                                (int)pMP->GetReferenceKeyFrame()->mnFrameId;
                const int k = age < 20 ? 0 : (age < 50 ? 1 : (age < 100 ? 2 : (age < 200 ? 3 : 4)));
                vb[k].push_back(zl - zc);
            }
            if (i < (int)mvDepthNN.size() && mvDepthNN[i] > 0.f)
                vdz_nn.push_back(mvDepthNN[i] - zc);
        }
        if (!vdz.empty())
        {
            std::sort(vdz.begin(), vdz.end());
            const double med = vdz[vdz.size() / 2];
            double a = 0.0;
            for (float d : vdz) a += std::fabs(d);
            msum += med; asum += a / vdz.size(); ++n_dz; ++n_frames;
        }
        static int cnt2 = 0;
        double nn_med = 0.0, nn_mabs = 0.0;
        if (!vdz_nn.empty())
        {
            std::sort(vdz_nn.begin(), vdz_nn.end());
            nn_med = vdz_nn[vdz_nn.size() / 2];
            double a = 0.0;
            for (float d : vdz_nn) a += std::fabs(d);
            nn_mabs = a / vdz_nn.size();
        }
        if (++cnt2 % 20 == 1 && n_frames > 0)
            std::cout << "[ DEPTH-CHK ] frame " << mnLidarFrameId
                      << "  n=" << vdz.size()
                      << "  median dz=" << std::fixed << std::setprecision(3) << (vdz.empty() ? 0.0 : vdz[vdz.size() / 2])
                      << " m  running mean median=" << msum / n_dz
                      << " m  mean |dz|=" << asum / n_dz << " m"
                      << "   [NN<=2px: n=" << vdz_nn.size()
                      << " median=" << nn_med << " mean|dz|=" << nn_mabs << "]" << std::endl;
        std::cout << "[ DEPTH-AGE ]";
        const char *lbl[5] = {"<20f", "20-50", "50-100", "100-200", ">200"};
        for (int k = 0; k < 5; ++k)
        {
            if (vb[k].empty()) { std::cout << "  " << lbl[k] << ": -"; continue; }
            std::sort(vb[k].begin(), vb[k].end());
            std::cout << "  " << lbl[k] << ": n=" << vb[k].size()
                      << " med=" << std::fixed << std::setprecision(2)
                      << vb[k][vb[k].size() / 2];
        }
        std::cout << std::endl;
    }

    static int diag_cnt = 0;
    if (++diag_cnt % 20 == 1)
    {
        std::cout << "[ LiDAR-OBS ] frame " << mnLidarFrameId
                  << "  state: vis_ok=" << (vis_ok ? 1 : 0) << " step=" << std::fixed
                  << std::setprecision(3) << dp << " m"
                  << "  reg: ok=" << (mLidarObs.ok ? 1 : 0) << " corr=" << mLidarObs.n_corr
                  << " rms=" << std::setprecision(4) << mLidarObs.rms
                  << " dstate=" << dp_reg << " m/" << std::setprecision(2) << dth_reg << " deg"
                  << "  map=" << mpLidarMap->size() << "/" << mpLidarMap->voxelCount()
                  << "  insert=" << (fit_ok ? "on" : "OFF") << (ramp_up ? "(ramp)" : "")
                  << "  degen: cond=" << std::scientific << std::setprecision(1) << mLidarObs.cond << std::fixed
                  << " strong=" << mLidarObs.n_strong
                  << " xi=" << std::setprecision(3) << mLidarObs.xi_raw << "->" << mLidarObs.xi_kept << " m"
                  << "  fit=" << std::setprecision(3) << rms_surf << "/" << rms_corner
                  << " (surf_ok " << n_surf_ok << ")"
                  << "  edges=" << mCurrentFrame.mvLidarConstraints.size()
                  << "  inl=" << mnMatchesInliers
                  << "  icp_ok/fail=" << mnLidarIcpOk << "/" << mnLidarIcpFail
                  << "  insert_ok=" << mnLidarInsertOk << "/"
                  << (mnLidarInsertOk + mnLidarInsertSkip)
                  << "  ins_dt=" << std::setprecision(4) << mfLidarInsertOffset << " m"
                  << "  guard=" << mnPoseGuardTrips << " vel=" << mnVelGuardTrips
                  << std::endl;
    }
    DiagnoseLidarAlign();
}

// ---------------------------------------------------------------------------
//  LiDAR rescue: keep the visual state machine out of LOST when the LiDAR
//  observation can still place this frame.
// ---------------------------------------------------------------------------
// The sweep of this frame already carries its own observation of the shared
// state: a registration against the LiDAR local map that does not depend on the
// visual associations at all. When those associations collapse the state
// machine has nothing else to fall back on, and after time_recently_lost it goes
// to LOST and calls CreateMapInAtlas() -- a brand new map plus a fresh visual
// initialisation. That is precisely what the LiDAR observation makes
// unnecessary: the pose is still observable, so whatever visual matches survived
// can be re-associated, and the local mapper triangulates them into the *same*
// map as soon as there is parallax.
//
// Nothing is changed unless the registration certifies itself (correlation
// count + RMS) and the re-run of TrackLocalMap recovers enough inliers. On
// failure the frame pose is restored, so this path can only help.
bool Tracking::TryRescueWithLidar()
{
    static const bool enabled = []() {
        const char *e = getenv("ORB3_LIDAR_RESCUE");
        return (e == nullptr) ? 1 : std::atoi(e);
    }();
    if (!enabled) return false;
    if (!mbHasLidarFrame || mCurLidarPtsd.size() < 200) return false;
    if (!mpLidarMap || mpLidarMap->voxelCount() < 400) return false;
    if (mCurrentFrame.mTcw.empty()) return false;
    Map *pMap = mpAtlas->GetCurrentMap();
    if (!pMap) return false;
    // A non-inertial map is never "IMU initialized", so this gate used to disable
    // the rescue for the whole monocular architecture -- precisely the case where
    // the LiDAR channel is the *designed* pose source and there is no inertial
    // prediction to fall back on. Measured (results/mono_first, mono_noedges,
    // mono_reset): monocular runs lose visual tracking after 12-30 s, the state
    // machine goes LOST, and CreateMapInAtlas() is reached -- which then hangs the
    // node (no trajectory is ever written). The same hang happens in an inertial
    // run that reaches a map switch (results/base_precheck/r3), so avoiding the
    // switch is the only route to a trajectory until that bug is fixed.
    const bool inertial_map = pMap->IsInertial();
    if (inertial_map && !pMap->isImuInitialized()) return false;

    // Seed with the inertial prediction of this frame. GetImuPose() returns the
    // body pose that PredictStateIMU()/the last good frame left in the Frame,
    // i.e. exactly the quantity the registration wants -- and deliberately not
    // the visual result, which is what failed in this branch.
    // In a non-inertial run there is no inertial prediction, and the visual result
    // is exactly what just failed, so the LiDAR channel's own last pose is used.
    const cv::Mat Twb_cv = (!inertial_map && mbLidarTwbValid) ? mLidarTwb
                                                              : mCurrentFrame.GetImuPose();
    if (Twb_cv.empty()) return false;
    Eigen::Matrix4d Twb_pred = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 3; ++i)
    {
        Twb_pred(i, 3) = Twb_cv.at<float>(i, 3);
        for (int j = 0; j < 3; ++j) Twb_pred(i, j) = Twb_cv.at<float>(i, j);
    }
    if (!Twb_pred.allFinite()) return false;

    const LidarObs obs = LidarRegistration(Twb_pred);
    if (!obs.ok) return false;
    if (obs.n_corr < 200 || obs.rms > 0.06) return false;

    ++mnLidarRescuesTried;

    // Keep the old pose so a failed retry leaves no trace.
    const cv::Mat Tcw_before = mCurrentFrame.mTcw.clone();
    const int inl_before = mnMatchesInliers;

    Eigen::Quaterniond q(obs.Twb.block<3, 3>(0, 0));
    q.normalize();
    const Eigen::Matrix3d R = q.toRotationMatrix();   // registration R is not exactly orthogonal
    cv::Mat Rwb(3, 3, CV_32F), twb(3, 1, CV_32F), Vwb(3, 1, CV_32F);
    for (int i = 0; i < 3; ++i)
    {
        twb.at<float>(i) = obs.Twb(i, 3);
        Vwb.at<float>(i) = (mCurrentFrame.mVw.rows == 3) ? mCurrentFrame.mVw.at<float>(i) : 0.f;
        for (int j = 0; j < 3; ++j) Rwb.at<float>(i, j) = R(i, j);
    }
    mCurrentFrame.SetImuPoseVelocity(Rwb, twb, Vwb);

    // Re-associate with the new pose, and count what came back. Deliberately NOT
    // TrackLocalMap():
    //   1. it runs Optimizer::PoseInertialOptimizationLastFrame, which consumes
    //      Frame::mpcpi; calling it a second time in the same frame dereferences
    //      that constraint again and segfaults inside EdgePriorPoseImu
    //      (verified under gdb, tools/gdb_viba.sh -- that crash is what killed
    //      2 of 3 runs of results/ab_insert_always/alw1);
    //   2. re-optimising would hand the pose straight back to the visual
    //      residuals that just failed, which is the opposite of a rescue.
    mCurrentFrame.mvbOutlier.assign(mCurrentFrame.N, false);
    UpdateLocalMap();
    SearchLocalPoints();
    int inl = 0;
    for (int i = 0; i < mCurrentFrame.N; ++i)
        if (mCurrentFrame.mvpMapPoints[i] && !mCurrentFrame.mvbOutlier[i]) ++inl;

    if (inl < mnRescueMinInliers)
    {
        mCurrentFrame.SetPose(Tcw_before);
        mnMatchesInliers = inl_before;
        return false;
    }
    mnMatchesInliers = inl;
    // The adopted pose *is* a registration result, so it is also the freshest
    // pose the LiDAR channel has: keep the LiDAR chain's own state in step with it.
    mLidarTwb = Converter::toCvMat(obs.Twb);
    mbLidarTwbValid = true;
    ++mnLidarRescues;
    AppendPoseTrace("rescue");
    std::cout << "[ LiDAR-RESCUE ] frame " << mCurrentFrame.mnId
              << "  corr=" << obs.n_corr
              << " rms=" << std::fixed << std::setprecision(4) << obs.rms
              << "  inliers " << inl_before << " -> " << mnMatchesInliers
              << "  (tried " << mnLidarRescuesTried << ", ok " << mnLidarRescues << ")"
              << std::endl;
    return true;
}

// ---------------------------------------------------------------------------
//  Pose provenance: which code path actually set this frame's pose?
// ---------------------------------------------------------------------------
// Four hypotheses about the large frame-to-frame jumps were tested with A/B
// switches and all four were rejected (map freezing, pose-optimisation local
// minima, loop closure, rescue). The remaining fact is stark: a run can have
// 1 map, 0 resets, 0 LOST frames, 0 relocalisation attempts, 0 time gaps, and
// still contain 150 frames whose pose moves more than a metre in 0.1 s while
// the median step is 3.7 cm against a 3.0 cm reference. Guessing further is
// useless, so the pipeline now records the branches that ran and prints them
// whenever a step exceeds ORB3_JUMP_TH (default 0.5 m).
void Tracking::AppendPoseTrace(const char *tag)
{
    static const bool trace_on = []() {
        const char *e = getenv("ORB3_POSE_TRACE");
        return (e == nullptr) ? 1 : std::atoi(e);
    }();
    if (!trace_on) return;
    if (!mPoseTrace.empty()) mPoseTrace += '>';
    mPoseTrace += tag;
}

// Record one frame into the pre-jump ring buffer. The runaway took several rounds
// to characterise, and every wrong guess came from reading a single number at the
// jump; what is actually needed is the few frames *before* it.
void Tracking::PushBlip()
{
    static const bool on = []() {
        const char *e = getenv("ORB3_BLIP");
        return (e == nullptr) ? 1 : std::atoi(e);
    }();
    if (!on) return;
    FrameBlip &b = mBlip[mBlipHead];
    b.id = mCurrentFrame.mnId;
    b.t = mCurrentFrame.mTimeStamp;
    b.inl = mnMatchesInliers;
    b.lidar_ok = mLidarObs.ok ? 1 : 0;
    b.pred_is_kf = (mPredBranch == "kf") ? 1 : 0;
    b.dprev = mPredStep;
    const IMU::Bias &bias = mCurrentFrame.mImuBias;
    b.ba[0] = bias.bax; b.ba[1] = bias.bay; b.ba[2] = bias.baz;
    b.bg[0] = bias.bwx; b.bg[1] = bias.bwy; b.bg[2] = bias.bwz;
    cv::Mat Rp, tp;
    if (ImuPoseFromTcw(mCurrentFrame, Rp, tp) && !mPrevtcwb.empty() && mPrevtcwb.rows == 3)
        b.vnorm = cv::norm(tp - mPrevtcwb);
    else
        b.vnorm = -1.0;
    if (!mCurrentFrame.mVw.empty() && mCurrentFrame.mVw.rows == 3)
        b.dv = cv::norm(mCurrentFrame.mVw);
    mBlipHead = (mBlipHead + 1) % mnBlipMax;
    if (mBlipCount < mnBlipMax) ++mBlipCount;
}

void Tracking::DumpBlips(const char *why)
{
    static const bool on = []() {
        const char *e = getenv("ORB3_BLIP");
        return (e == nullptr) ? 1 : std::atoi(e);
    }();
    if (!on || mBlipCount == 0) return;
    std::cout << "[ BLIP ] " << why << "  (oldest first)" << std::endl;
    for (int k = 0; k < mBlipCount; ++k)
    {
        const int idx = (mBlipHead - mBlipCount + k + 2 * mnBlipMax) % mnBlipMax;
        const FrameBlip &b = mBlip[idx];
        std::cout << "   f=" << b.id
                  << " step=" << std::fixed << std::setprecision(3) << b.vnorm
                  << " |V|=" << b.dv
                  << " dprev=" << b.dprev
                  << " ba=(" << b.ba[0] << "," << b.ba[1] << "," << b.ba[2] << ")"
                  << " bg=(" << b.bg[0] << "," << b.bg[1] << "," << b.bg[2] << ")"
                  << " inl=" << b.inl << " lidar=" << b.lidar_ok
                  << " pred=" << (b.pred_is_kf ? "kf" : "fr") << std::endl;
    }
}

void Tracking::LogPoseProvenance()
{
    static const double th = []() {
        const char *e = getenv("ORB3_JUMP_TH");
        return (e == nullptr) ? 0.5 : std::atof(e);
    }();
    if (mCurrentFrame.mTcw.empty()) { mPoseTrace.clear(); return; }
    PushBlip();   // fill the ring before the comparison, so a jump sees its history

    const cv::Mat Ow = mCurrentFrame.GetCameraCenter();
    if (!mPrevCamCenter.empty() && Ow.rows == mPrevCamCenter.rows && Ow.cols == mPrevCamCenter.cols)
    {
        const double step = cv::norm(Ow - mPrevCamCenter);
        // Which frame is the reference, and what does the pipeline's own previous
        // frame say? Track() has early returns that skip
        // `mLastFrame = Frame(mCurrentFrame)`, so a comparison can silently span a
        // gap -- and printing both steps separates "the pose moved" from
        // "the bookkeeping moved".
        const int gap = (mPrevFrameId >= 0) ? (mCurrentFrame.mnId - mPrevFrameId) : -1;
        // Everything below is derived from mTcw; the previous frame is the
        // snapshot taken at the end of the last call, never mLastFrame (which
        // Track() has already overwritten by the time this runs).
        cv::Mat Rc, tc, Rc_cached, tc_cached;
        const bool ok_cur = ImuPoseFromTcw(mCurrentFrame, Rc, tc);
        const bool ok_cache = !mPrevtcwb.empty() && mPrevtcwb.rows == 3;
        const double step_imu = (ok_cur && ok_cache) ? cv::norm(tc - mPrevtcwb) : -1.0;
        // If the cached accessor disagrees with mTcw, mOw/mRwc are stale.
        ImuPoseFromTcw(mCurrentFrame, Rc_cached, tc_cached);
        const double desync = (ok_cur && !mCurrentFrame.mTcw.empty())
                              ? cv::norm(tc - mCurrentFrame.GetImuPosition()) : -1.0;
        if (step > th)
        {
            ++mnJumpLogged;
            DumpBlips("jump");
            std::cout << "[ POSE-JUMP ] frame " << mCurrentFrame.mnId
                      << "  step=" << std::fixed << std::setprecision(3) << step << " m"
                      << "  prev_id=" << mPrevFrameId << " gap=" << gap
                      << "  step_imu=" << std::setprecision(3) << step_imu << " m"
                      << "  desync=" << std::setprecision(4) << desync << " m"
                      << "  state=" << mState
                      << "  inl=" << mnMatchesInliers
                      << "  tracked=" << mCurrentFrame.N
                      << "  lidar_reg=" << (mLidarObs.ok ? 1 : 0)
                      << "  lidar_corr=" << mLidarObs.n_corr
                      << "  trace=" << mPoseTrace
                      // Was the jump already present in the inertial prediction?
                      // If d_pred is ~= step, PredictStateIMU() moved the pose and
                      // the estimator merely followed it -- a completely different
                      // fault from "the optimisation ran away".
                      << "  gtfAge=" << (mnFrameAtLastGtf < 0 ? -1 : (mCurrentFrame.mnId - mnFrameAtLastGtf))
                      << " resetImuAge=" << (mnFrameAtLastResetImu < 0 ? -1 : (mCurrentFrame.mnId - mnFrameAtLastResetImu))
                      << "  d_pred=" << [&]() -> std::string {
                             if (mCurrentFrame.mPredtwb.empty() || mCurrentFrame.mPredtwb.rows != 3)
                                 return std::string("none");
                             const cv::Mat tc = mCurrentFrame.GetImuPosition();
                             char buf[32];
                             std::snprintf(buf, sizeof(buf), "%.3f",
                                           cv::norm(tc - mCurrentFrame.mPredtwb));
                             return std::string(buf);
                         }()
                      << " m"
                      << "  pred=" << mPredBranch
                      << " kf=" << mPredKfId
                      << " t12=" << std::fixed << std::setprecision(3) << mPredT12
                      << " dprev=" << std::setprecision(3) << mPredStep
                      << std::endl;
        }
    }
    if (Ow.rows == 3) { mPrevCamCenter = Ow.clone(); mPrevFrameId = mCurrentFrame.mnId; }
    // ---- anchor position time series --------------------------------------
    if (mpLastKeyFrame)
    {
        const long long kfid = (long long)mpLastKeyFrame->mnId;
        const cv::Mat ap = mpLastKeyFrame->GetImuPosition();
        if (!mPrevAnchorPos.empty() && mPrevAnchorPos.rows == 3 && ap.rows == 3)
        {
            const double d_anchor = cv::norm(ap - mPrevAnchorPos);
            if (kfid != mPrevAnchorId || d_anchor > 0.50)
                std::cout << "[ ANCHOR ] frame " << mCurrentFrame.mnId
                          << "  kf " << mPrevAnchorId << " -> " << kfid
                          << "  |d_anchor|=" << std::fixed << std::setprecision(3) << d_anchor
                          << " m  |anchor|=" << cv::norm(ap) << " m" << std::endl;
        }
        if (ap.rows == 3) { mPrevAnchorPos = ap.clone(); mPrevAnchorId = kfid; }
    }

    // ---- keyframe anchor handover ----------------------------------------
    // PredictStateIMU() extrapolates from mpLastKeyFrame, so if a newly created
    // keyframe is not where the previous frame's prediction ended, the next
    // prediction jumps by that gap. Measured: 25.686 m in a single frame with
    // t12 = 0.2 s (PLAN_IESKF.md 1.18) -- impossible to integrate, so it has to
    // be the anchor. Both sides use GetImuPosition() so the convention offset
    // cancels; a one-frame staleness is negligible against a gap of metres.
    if (mpLastKeyFrame)
    {
        const int kfid = mpLastKeyFrame->mnId;
        if (kfid != mPrevLastKFId)
        {
            if (!mPrevImuPosCached.empty() && mPrevImuPosCached.rows == 3)
            {
                const cv::Mat tkf = mpLastKeyFrame->GetImuPosition();
                if (tkf.rows == 3 && mPrevImuPosCached.rows == 3)
                {
                    const double gap_kf = cv::norm(tkf - mPrevImuPosCached);
                    if (gap_kf > 0.20)
                        std::cout << "[ KF-HANDOVER ] kf " << mPrevLastKFId << " -> " << kfid
                                  << "  frame " << mCurrentFrame.mnId
                                  << "  gap=" << std::fixed << std::setprecision(3)
                                  << gap_kf << " m" << std::endl;
                }
            }
            mPrevLastKFId = kfid;
        }
    }
    mPrevImuPosCached = mCurrentFrame.GetImuPosition().clone();
    {
        cv::Mat Rs, ts;
        if (ImuPoseFromTcw(mCurrentFrame, Rs, ts)) mPrevtcwb = ts.clone();
    }
    mPoseTrace.clear();
}

// ---------------------------------------------------------------------------
//  Map resets are OFF by default in this system
// ---------------------------------------------------------------------------
// ResetActiveMap() throws away the visual map and starts a new world frame. In a
// LiDAR-visual-inertial system that is the wrong trade: the LiDAR front-end can
// still produce a pose when the visual associations collapse, the back-end factor
// graph carries LiDAR edges, and visual points can be triangulated later once
// there is parallax again -- the new points then attach to the map through the
// LiDAR links that never failed. The same holds in reverse: if the LiDAR channel
// degrades, the visual local map keeps accumulating.
// Every measured jump was preceded by a reset, so the reset itself is the thing
// to remove rather than patch. ORB3_ALLOW_RESET=1 restores the original policy.
static bool ResetsAllowed()
{
    static const bool allow = []() {
        const char *e = getenv("ORB3_ALLOW_RESET");
        return (e != nullptr) && (std::atoi(e) != 0);
    }();
    return allow;
}

// Single gate for adopting a prediction anchor.
// PredictStateIMU() extrapolates from mpLastKeyFrame, so adopting a keyframe that
// sits metres away from the current anchor teleports the whole prediction, and
// the pose optimisation then reproduces it faithfully (measured: d_pred=0.017 m
// while the pose jumped 12.578 m). Measured root cause of the remaining jumps: of
// 534 anchor switches in one run, 533 moved the anchor by <= 0.71 m, and the one
// at 12.574 m produced the only jump (PLAN_IESKF.md 1.38).
// Every assignment to mpLastKeyFrame goes through here -- CreateNewKeyFrame,
// ResetFrameIMU, CreateInitialMapMonocular and the stereo initialisation were
// separate paths, and only the first was guarded before.
// Remember where the anchor was before it is dropped, so the gate can still
// validate the first adoption after a reset. Without this the seven places that
// set mpLastKeyFrame to NULL left the next keyframe unvalidated, and that is
// exactly where the remaining ~11 m anchor teleports slipped through
// (PLAN_IESKF.md 1.40).
void Tracking::ReleaseAnchor()
{
    if (mpLastKeyFrame)
    {
        const cv::Mat p = mpLastKeyFrame->GetImuPosition();
        if (p.rows == 3) mNullAnchorPos = p.clone();
        // Release the anchor. Every call site is one of ORB-SLAM3's original
        // "mpLastKeyFrame = static_cast<KeyFrame*>(NULL);" points -- map switch
        // (CreateMapInAtlas), LOST, and both reset paths -- and AdoptAnchor()
        // reads mNullAnchorPos precisely when the anchor is NULL, so remembering
        // the position and then clearing the pointer is the whole intent.
        //
        // This line used to be a bare self-call `ReleaseAnchor();`. With -O3 that
        // is a tail call, so the function became an INFINITE LOOP that allocated
        // in cv::Mat::clone() on every iteration. Measured with gdb
        // (tools/gdb_hang_mono.sh, results/gdb_hang/gdb.log): the tracking thread
        // spins in Tracking::ReleaseAnchor while the LocalMapping, LoopClosing and
        // Viewer threads are all idle in usleep -- i.e. not a lock deadlock. The
        // node stops processing frames, never handles SIGINT, is SIGKILLed by the
        // launch, and therefore never writes a trajectory. That is the whole
        // "0 poses / died" failure mode: it hit 1 of 3 default imu_monocular runs
        // (every run that reached a map switch) and 3 of 3 monocular runs.
        mpLastKeyFrame = static_cast<KeyFrame *>(NULL);
    }
}

bool Tracking::AdoptAnchor(KeyFrame *pKF)
{
    if (!pKF) return false;
    static const double max_gap = []() {
        const char *e = getenv("ORB3_ANCHOR_MAX_GAP");
        return (e == nullptr) ? 1.0 : std::atof(e);
    }();
    // [TIDY 2026-12-20] The gate exists to stop PredictStateIMU() from extrapolating
    // from an anchor that teleported -- it is an INERTIAL guard, and only the two
    // IMU modes ever read mpLastKeyFrame as a prediction anchor. In plain
    // STEREO/RGBD/MONOCULAR it has nothing to protect and only rejects legitimate
    // keyframes: measured on TUM-VI corridor4 pure stereo it fired 275 times and
    // cost ~0.04 m ATE + 2 extra map re-creations (0.1825 with the gate vs 0.1421
    // with ORB3_ANCHOR_MAX_GAP=0); in IMU_STEREO it fires 0 times.
    const bool anchor_is_inertial =
        (mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO);
    if (anchor_is_inertial && max_gap > 0.0)
    {
        const cv::Mat a_new = pKF->GetImuPosition();
        cv::Mat a_old;
        if (mpLastKeyFrame) a_old = mpLastKeyFrame->GetImuPosition();
        else if (!mNullAnchorPos.empty()) a_old = mNullAnchorPos;
        if (a_new.rows == 3 && a_old.rows == 3)
        {
            const double gap = cv::norm(a_new - a_old);
            if (gap > max_gap)
            {
                ++mnAnchorRejects;
                // The reference is mNullAnchorPos exactly when mpLastKeyFrame is
                // NULL (ReleaseAnchor() remembered it before a map switch or a
                // reset), and this branch prints the reference's id -- so the id
                // must not be dereferenced unconditionally. Measured: SIGSEGV in
                // AdoptAnchor <- CreateInitialMapMonocular <- MonocularInitialization
                // on every re-initialisation after a map switch, i.e. every
                // monocular run that got past its first map (results/gdb_crash).
                std::cout << "[ ANCHOR-REJECT ] kf " << pKF->mnId << " is "
                          << std::fixed << std::setprecision(3) << gap
                          << " m from anchor "
                          << (mpLastKeyFrame ? "kf " + std::to_string(mpLastKeyFrame->mnId)
                                             : std::string("(released)"))
                          << " (limit " << max_gap << " m) -- not adopted, total="
                          << mnAnchorRejects << std::endl;
                return false;
            }
        }
    }
    mpLastKeyFrame = pKF;
    return true;
}

void Tracking::Track()
{
#ifdef SAVE_TIMES
    mTime_PreIntIMU = 0;
    mTime_PosePred = 0;
    mTime_LocalMapTrack = 0;
    mTime_NewKF_Dec = 0;
#endif

    if (bStepByStep)
    {
        while(!mbStep)
            usleep(500);
        mbStep = false;
    }

    if(mpLocalMapper->mbBadImu)
    {
        cout << "TRACK: Reset map because local mapper set the bad imu flag " << endl;
        if (ResetsAllowed()) mpSystem->ResetActiveMap();
        else std::cout << "[ NO-RESET ] suppressed ResetActiveMap()" << std::endl;
        return;
    }

    Map* pCurrentMap = mpAtlas->GetCurrentMap();

    if(mState!=NO_IMAGES_YET)
    {
        if(mLastFrame.mTimeStamp>mCurrentFrame.mTimeStamp)
        {
            cerr << "ERROR: Frame with a timestamp older than previous frame detected!" << endl;
            unique_lock<mutex> lock(mMutexImuQueue);
            mlQueueImuData.clear();
            CreateMapInAtlas();
            return;
        }
        else if(mCurrentFrame.mTimeStamp>mLastFrame.mTimeStamp+1.0)
        {
            cout << "id last: " << mLastFrame.mnId << "    id curr: " << mCurrentFrame.mnId << endl;
            if(mpAtlas->isInertial())
            {

                if(mpAtlas->isImuInitialized())
                {
                    cout << "Timestamp jump detected. State set to LOST. Reseting IMU integration..." << endl;
                    if(!pCurrentMap->GetIniertialBA2())
                    {
                        if (ResetsAllowed()) mpSystem->ResetActiveMap();
        else std::cout << "[ NO-RESET ] suppressed ResetActiveMap()" << std::endl;
                    }
                    else
                    {
                        CreateMapInAtlas();
                    }
                }
                else
                {
                    cout << "Timestamp jump detected, before IMU initialization. Reseting..." << endl;
                    if (ResetsAllowed()) mpSystem->ResetActiveMap();
        else std::cout << "[ NO-RESET ] suppressed ResetActiveMap()" << std::endl;
                }
            }

            return;
        }
    }


    if ((mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO) && mpLastKeyFrame)
        mCurrentFrame.SetNewBias(mpLastKeyFrame->GetImuBias());

    // per-frame: cleared here, set again by SeedPoseFromLidarOnly() below
    mbPoseFromLidarThisFrame = false;

    if(mState==NO_IMAGES_YET)
    {
        mState = NOT_INITIALIZED;
    }

    mLastProcessedState=mState;

    if ((mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO) && !mbCreatedMap)
    {
#ifdef SAVE_TIMES
        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
#endif
        PreintegrateIMU();
#ifdef SAVE_TIMES
        std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();

        mTime_PreIntIMU = std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(t1 - t0).count();
#endif


    }
    mbCreatedMap = false;

    // Get Map Mutex -> Map cannot be changed
    unique_lock<mutex> lock(pCurrentMap->mMutexMapUpdate);

    mbMapUpdated = false;

    int nCurMapChangeIndex = pCurrentMap->GetMapChangeIndex();
    int nMapChangeIndex = pCurrentMap->GetLastMapChange();
    if(nCurMapChangeIndex>nMapChangeIndex)
    {
        // cout << "Map update detected" << endl;
        pCurrentMap->SetLastMapChange(nCurMapChangeIndex);
        mbMapUpdated = true;
    }

    //std::cout << "T2" << std::endl;

    // ---- the LiDAR channel owns the pose (non-inertial runs) ---------------
    // The proven-clean channel on this sequence is the LiDAR one: FAST-LIVO2 with
    // the camera off never moves more than 8.01 cm between frames and never jumps,
    // and our own lidar_only path is 10.79-14.41 cm / 0 jumps. Vision is the part
    // that jumps, so it must never be the thing that *predicts* a pose: the
    // registration produces the initial value and the visual reprojection edges
    // refine it (Optimizer::PoseOptimization, ORB3_LIDAR_EDGES_MONO).
    //
    // ORB3_LIDAR_POSE_INIT=1 (default): every frame starts from a fresh LiDAR
    //   registration of its own sweep.
    //   =0: only frames without a visual pose are seeded (the previous behaviour).
    // An inertial run is untouched either way: there SetImuPoseVelocity() also
    // writes mVw and mVelocity is derived from consecutive mTcw, so injecting a
    // pose would change the VIO state machine.
    const bool lidar_own_pose = []() {
        const char *e = getenv("ORB3_LIDAR_OWN_POSE");
        return (e == nullptr) ? 1 : std::atoi(e);
    }();
    static const bool lidar_pose_init = []() {
        const char *e = getenv("ORB3_LIDAR_POSE_INIT");
        return (e == nullptr) ? 1 : std::atoi(e);
    }();
    const bool lidar_owns_pose = lidar_own_pose && !mpAtlas->isInertial() && mbHasLidarFrame;
    if (lidar_owns_pose && (lidar_pose_init || mCurrentFrame.mTcw.empty()))
        SeedPoseFromLidarOnly();

    if(mState==NOT_INITIALIZED)
    {
        // Policy: once a map exists the visual side is NEVER re-initialised. A
        // re-initialisation replaces a working world frame with a freshly built one
        // (measured: results/lidarpose/r3 re-initialised mid-run and the two world
        // frames disagreed by metres -- that run's only >1 m jump). The pose does
        // not need it any more: the LiDAR observation still places this frame, and
        // visual points can be re-triangulated later because the pose they hang
        // from is known.
        if (lidar_owns_pose && lidar_pose_init && mbLidarTwbValid &&
            mpAtlas->GetCurrentMap()->KeyFramesInMap() > 0)
        {
            OptimizeFrameFromLidarBase();
            mLastFrame = Frame(mCurrentFrame);
            return;
        }

        if(mSensor==System::STEREO || mSensor==System::RGBD || mSensor==System::IMU_STEREO)
            StereoInitialization();
        else
        {
            MonocularInitialization();
        }

        mpFrameDrawer->Update(this);

        if(mState!=OK) // If rightly initialized, mState=OK
        {
            // The LiDAR channel does not depend on the visual map and must keep
            // running while vision has none: the registration is the only source
            // of a body pose during initialisation, and its map has to grow or the
            // registration will have nothing to align to. PrepareLidarConstraints()
            // first because the map update consumes this frame's features.
            // Only in the non-inertial architecture: during an inertial monocular
            // initialisation the state machine has no pose to give away (measured
            // before this change: mono stalls here, see PLAN_IESKF §1.50).
            if (mbHasLidarFrame && !mpAtlas->isInertial())
            {
                PrepareLidarConstraints();
                UpdateLidarMapAndDiagnose();
            }
            mLastFrame = Frame(mCurrentFrame);
            return;
        }

        if(mpAtlas->GetAllMaps().size() == 1)
        {
            mnFirstFrameId = mCurrentFrame.mnId;
        }
    }
    else
    {
        // System is initialized. Track Frame.
        bool bOK;

        // Initial camera pose estimation using motion model or relocalization (if tracking is lost)
        if(!mbOnlyTracking)
        {
#ifdef SAVE_TIMES
        std::chrono::steady_clock::time_point timeStartPosePredict = std::chrono::steady_clock::now();
#endif

            // State OK
            // Local Mapping is activated. This is the normal behaviour, unless
            // you explicitly activate the "only tracking" mode.
            if(mState==OK)
            {

                // Local Mapping might have changed some MapPoints tracked in last frame
                CheckReplacedInLastFrame();

                if(lidar_owns_pose && lidar_pose_init)
                {
                    // The pose already is the LiDAR registration of this frame, and
                    // mCurrentFrame carries it. TrackWithMotionModel() starts with
                    // `mCurrentFrame.SetPose(mVelocity*mLastFrame.mTcw)`, i.e. it
                    // would overwrite exactly that initial value with the visual
                    // constant-velocity extrapolation -- the thing measured to jump.
                    // So go straight to the reference-keyframe association, then
                    // TrackLocalMap() refines the pose with reprojection + LiDAR
                    // edges from that same starting point.
                    AppendPoseTrace("lidar+refKF");
                    bOK = TrackReferenceKeyFrame();
                }
                else if((mVelocity.empty() && !pCurrentMap->isImuInitialized()) || mCurrentFrame.mnId<mnLastRelocFrameId+2)
                {
                    //Verbose::PrintMess("TRACK: Track with respect to the reference KF ", Verbose::VERBOSITY_DEBUG);
                    AppendPoseTrace("refKF");
                    bOK = TrackReferenceKeyFrame();
                }
                else
                {
                    //Verbose::PrintMess("TRACK: Track with motion model", Verbose::VERBOSITY_DEBUG);
                    AppendPoseTrace("moModel");
                    bOK = TrackWithMotionModel();
                    // [DELIBERATE DEVIATION -- do not "fix" this back to upstream]
                    // The tracing line sits between the `if` and its statement, so
                    // TrackReferenceKeyFrame() runs on EVERY frame, not only when the
                    // motion model failed. That is obviously not what upstream wrote:
                    //      bOK = TrackWithMotionModel();
                    //      if(!bOK) bOK = TrackReferenceKeyFrame();
                    // It was measured on CBD_Building_01 (VIO, monocular, toff=0.10):
                    //      unconditional (this)      : RECENTLY_LOST 0-1, poses 1075-1076
                    //      restored upstream guard  : RECENTLY_LOST 26 (22 state flips),
                    //                                 poses 1070
                    // i.e. the accidental behaviour is a RESCUE: after the IMU/visual
                    // motion model sets a pose, TrackReferenceKeyFrame re-derives it from
                    // BoW matches against the reference keyframe + PoseOptimization. The
                    // IMU branch of TrackWithMotionModel returns true unconditionally
                    // (PredictStateIMU; return true), so with the upstream guard this
                    // function is never called and the tracker is left with the raw
                    // prediction only -- 22 losses in one run.
                    // NOTE the cost: on the frames where TrackReferenceKeyFrame finds
                    // < 15 BoW matches it returns false and bOK becomes false even though
                    // the motion model succeeded. Replacing this with an explicit
                    // two-hypothesis comparison (keep whichever has more inliers) is the
                    // proper fix; until then this is the measured-better behaviour.
                    //
                    // [TIDY 2026-12-20] The rescue is only justified where
                    // TrackWithMotionModel's IMU branch returns true unconditionally,
                    // i.e. in the two IMU modes. In plain STEREO/RGBD/MONOCULAR the
                    // motion model reports failure honestly and upstream's guard is
                    // correct -- and there the unconditional call is a REGRESSION:
                    // measured on TUM-VI corridor4 pure stereo,
                    //      upstream guard  : 1927 poses, 0 lost, ATE 0.1517 m
                    //      unconditional   : 1690 poses, 1 lost, ATE 0.1825 m
                    // ORB3_FORCE_REF_KF=0/1 overrides the default.
                    const char *frefEnv = getenv("ORB3_FORCE_REF_KF");
                    const bool force_ref_kf = (frefEnv != nullptr)
                        ? (std::atoi(frefEnv) != 0)
                        : (mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO);
                    if(force_ref_kf || !bOK)
                    {
                        if(!bOK)
                            AppendPoseTrace("refKF");
                        bOK = TrackReferenceKeyFrame();
                    }
                }


                if (!bOK)
                {
                    if ( mCurrentFrame.mnId<=(mnLastRelocFrameId+mnFramesToResetIMU) &&
                         (mSensor==System::IMU_MONOCULAR || mSensor==System::IMU_STEREO))
                    {
                        mState = LOST;
                    }
                    else if(pCurrentMap->KeyFramesInMap()>10)
                    {
                        cout << "KF in map: " << pCurrentMap->KeyFramesInMap() << endl;
                        mState = RECENTLY_LOST;
                        mTimeStampLost = mCurrentFrame.mTimeStamp;
                        //mCurrentFrame.SetPose(mLastFrame.mTcw);
                    }
                    else
                    {
                        mState = LOST;
                    }
                }
            }
            else
            {

                if (mState == RECENTLY_LOST)
                {
                    Verbose::PrintMess("Lost for a short time", Verbose::VERBOSITY_NORMAL);

                    bOK = true;
                    if((mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO))
                    {
                        if(pCurrentMap->isImuInitialized())
                            PredictStateIMU();
                        else
                            bOK = false;

                        if (mCurrentFrame.mTimeStamp-mTimeStampLost>time_recently_lost)
                        {
                            mState = LOST;
                            Verbose::PrintMess("Track Lost...", Verbose::VERBOSITY_NORMAL);
                            bOK=false;
                        }
                    }
                    else
                    {
                        // TODO fix relocalization
                        AppendPoseTrace("reloc");
                        bOK = Relocalization();
                        if(!bOK)
                        {
                            mState = LOST;
                            Verbose::PrintMess("Track Lost...", Verbose::VERBOSITY_NORMAL);
                            bOK=false;
                        }
                    }
                }
                else if (mState == LOST)
                {
                    if (lidar_owns_pose && lidar_pose_init && mbLidarTwbValid)
                    {
                        // The LiDAR channel still observes this frame, so there is
                        // nothing to recover from: keep the map and keep tracking.
                        // (A map switch would start a new world frame -- measured as
                        // the only source of >1 m jumps in the monocular runs.)
                        mState = OK;
                        bOK = true;
                        ++mnMapSwitchesAvoided;
                    }
                    else
                    {
                    Verbose::PrintMess("A new map is started...", Verbose::VERBOSITY_NORMAL);

                    if (pCurrentMap->KeyFramesInMap()<10)
                    {
                        AppendPoseTrace("resetMap");
                        if (ResetsAllowed()) mpSystem->ResetActiveMap();
        else std::cout << "[ NO-RESET ] suppressed ResetActiveMap()" << std::endl;
                        cout << "Reseting current map..." << endl;
                    }else
                    {
                        AppendPoseTrace("newMap");
                        CreateMapInAtlas();
                    }

                    if(mpLastKeyFrame)
                        ReleaseAnchor();

                    Verbose::PrintMess("done", Verbose::VERBOSITY_NORMAL);

                    return;
                    }
                }
            }


#ifdef SAVE_TIMES
        std::chrono::steady_clock::time_point timeEndPosePredict = std::chrono::steady_clock::now();

        mTime_PosePred = std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(timeEndPosePredict - timeStartPosePredict).count();
#endif

        }
        else
        {
            // Localization Mode: Local Mapping is deactivated (TODO Not available in inertial mode)
            if(mState==LOST)
            {
                if(mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO)
                    Verbose::PrintMess("IMU. State LOST", Verbose::VERBOSITY_NORMAL);
                AppendPoseTrace("reloc");
                bOK = Relocalization();
            }
            else
            {
                if(!mbVO)
                {
                    // In last frame we tracked enough MapPoints in the map
                    if(!mVelocity.empty())
                    {
                        AppendPoseTrace("moModel");
                    bOK = TrackWithMotionModel();
                    }
                    else
                    {
                        AppendPoseTrace("refKF");
                    bOK = TrackReferenceKeyFrame();
                    }
                }
                else
                {
                    // In last frame we tracked mainly "visual odometry" points.

                    // We compute two camera poses, one from motion model and one doing relocalization.
                    // If relocalization is sucessfull we choose that solution, otherwise we retain
                    // the "visual odometry" solution.

                    bool bOKMM = false;
                    bool bOKReloc = false;
                    vector<MapPoint*> vpMPsMM;
                    vector<bool> vbOutMM;
                    cv::Mat TcwMM;
                    if(!mVelocity.empty())
                    {
                        bOKMM = TrackWithMotionModel();
                        vpMPsMM = mCurrentFrame.mvpMapPoints;
                        vbOutMM = mCurrentFrame.mvbOutlier;
                        TcwMM = mCurrentFrame.mTcw.clone();
                    }
                    bOKReloc = Relocalization();

                    if(bOKMM && !bOKReloc)
                    {
                        mCurrentFrame.SetPose(TcwMM);
                        mCurrentFrame.mvpMapPoints = vpMPsMM;
                        mCurrentFrame.mvbOutlier = vbOutMM;

                        if(mbVO)
                        {
                            for(int i =0; i<mCurrentFrame.N; i++)
                            {
                                if(mCurrentFrame.mvpMapPoints[i] && !mCurrentFrame.mvbOutlier[i])
                                {
                                    mCurrentFrame.mvpMapPoints[i]->IncreaseFound();
                                }
                            }
                        }
                    }
                    else if(bOKReloc)
                    {
                        mbVO = false;
                    }

                    bOK = bOKReloc || bOKMM;
                }
            }
        }

        if(!mCurrentFrame.mpReferenceKF)
            mCurrentFrame.mpReferenceKF = mpReferenceKF;

        // If we have an initial estimation of the camera pose and matching. Track the local map.
        if(!mbOnlyTracking)
        {
            if(bOK)
            {
#ifdef SAVE_TIMES
                std::chrono::steady_clock::time_point time_StartTrackLocalMap = std::chrono::steady_clock::now();
#endif
                if(mbHasLidarFrame && !mCurrentFrame.mTcw.empty())
                    PrepareLidarConstraints();
                AppendPoseTrace("localMap");
                bOK = TrackLocalMap();
#ifdef SAVE_TIMES
                std::chrono::steady_clock::time_point time_EndTrackLocalMap = std::chrono::steady_clock::now();

                mTime_LocalMapTrack = std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(time_EndTrackLocalMap - time_StartTrackLocalMap).count();
#endif


            }
            if(!bOK)
                cout << "Fail to track local map!" << endl;
        }
        else
        {
            // mbVO true means that there are few matches to MapPoints in the map. We cannot retrieve
            // a local map and therefore we do not perform TrackLocalMap(). Once the system relocalizes
            // the camera we will use the local map again.
            if(bOK && !mbVO)
                if(mbHasLidarFrame && !mCurrentFrame.mTcw.empty())
                    PrepareLidarConstraints();
                AppendPoseTrace("localMap");
                bOK = TrackLocalMap();
        }

        if(bOK)
            mState = OK;
        else if (lidar_owns_pose && lidar_pose_init && mbLidarTwbValid)
        {
            // A visual association failure is NOT a tracking failure in this
            // architecture: the frame keeps the LiDAR pose and is optimised with the
            // residuals that still exist (LiDAR edges always; the surviving
            // reprojection edges when there are any). No re-initialisation, no
            // relocalisation, no new map -- the world frame survives, and visual
            // points are re-associated as soon as mapped structure is visible again.
            // Measured (results/mono_final): the number of >1 m jumps equalled
            // maps_created-1 in every run, i.e. the map switch was the jump.
            ++mnMapSwitchesAvoided;
            OptimizeFrameFromLidarBase();
            mState = OK;
            if (mnMapSwitchesAvoided % 50 == 1)
                std::cout << "[ LiDAR-POSE ] visual tracking failed at frame "
                          << mCurrentFrame.mnId
                          << " -- pose optimised from the LiDAR base instead (kept="
                          << mnMapSwitchesAvoided << ", inl=" << mnMatchesInliers
                          << ")" << std::endl;
        }
        else if (mState == OK)
        {
            if (mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO)
            {
                Verbose::PrintMess("Track lost for less than one second...", Verbose::VERBOSITY_NORMAL);
                if(!pCurrentMap->isImuInitialized() || !pCurrentMap->GetIniertialBA2())
                {
                    cout << "IMU is not or recently initialized. Reseting active map..." << endl;
                    if (ResetsAllowed()) mpSystem->ResetActiveMap();
        else std::cout << "[ NO-RESET ] suppressed ResetActiveMap()" << std::endl;
                }

                mState=RECENTLY_LOST;
            }
            else
                mState=LOST; // visual to lost

            if(mCurrentFrame.mnId>mnLastRelocFrameId+mMaxFrames)
            {
                mTimeStampLost = mCurrentFrame.mTimeStamp;
            }
        }

        // Save frame if recent relocalization, since they are used for IMU reset (as we are making copy, it shluld be once mCurrFrame is completely modified)
        if((mCurrentFrame.mnId<(mnLastRelocFrameId+mnFramesToResetIMU)) && (mCurrentFrame.mnId > mnFramesToResetIMU) && ((mSensor == System::IMU_MONOCULAR) || (mSensor == System::IMU_STEREO)) && pCurrentMap->isImuInitialized())
        {
            // TODO check this situation
            Verbose::PrintMess("Saving pointer to frame. imu needs reset...", Verbose::VERBOSITY_NORMAL);
            Frame* pF = new Frame(mCurrentFrame);
            pF->mpPrevFrame = new Frame(mLastFrame);

            // Load preintegration
            pF->mpImuPreintegratedFrame = new IMU::Preintegrated(mCurrentFrame.mpImuPreintegratedFrame);
        }

        if(pCurrentMap->isImuInitialized())
        {
            if(bOK)
            {
                if(mCurrentFrame.mnId==(mnLastRelocFrameId+mnFramesToResetIMU))
                {
                    cout << "RESETING FRAME!!!" << endl;
                    ResetFrameIMU();
                }
                else if(mCurrentFrame.mnId>(mnLastRelocFrameId+30))
                    mLastBias = mCurrentFrame.mImuBias;
            }
        }

        // Update drawer
        mpFrameDrawer->Update(this);
        if(!mCurrentFrame.mTcw.empty())
            mpMapDrawer->SetCurrentCameraPose(mCurrentFrame.mTcw);

        // Extended for the LiDAR-owns-pose architecture: a frame whose visual
        // associations were too few to "track" still has a certified LiDAR pose,
        // so it must reach the keyframe bookkeeping below instead of being dropped.
        if(bOK || mState==RECENTLY_LOST ||
           (lidar_owns_pose && lidar_pose_init && mbLidarTwbValid))
        {
            // Update motion model
            if(!mLastFrame.mTcw.empty() && !mCurrentFrame.mTcw.empty())
            {
                cv::Mat LastTwc = cv::Mat::eye(4,4,CV_32F);
                mLastFrame.GetRotationInverse().copyTo(LastTwc.rowRange(0,3).colRange(0,3));
                mLastFrame.GetCameraCenter().copyTo(LastTwc.rowRange(0,3).col(3));
                mVelocity = mCurrentFrame.mTcw*LastTwc;
            }
            else
                mVelocity = cv::Mat();

            if(mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO)
                mpMapDrawer->SetCurrentCameraPose(mCurrentFrame.mTcw);

            // Clean VO matches
            for(int i=0; i<mCurrentFrame.N; i++)
            {
                MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];
                if(pMP)
                    if(pMP->Observations()<1)
                    {
                        mCurrentFrame.mvbOutlier[i] = false;
                        mCurrentFrame.mvpMapPoints[i]=static_cast<MapPoint*>(NULL);
                    }
            }

            // Delete temporal MapPoints
            for(list<MapPoint*>::iterator lit = mlpTemporalPoints.begin(), lend =  mlpTemporalPoints.end(); lit!=lend; lit++)
            {
                MapPoint* pMP = *lit;
                delete pMP;
            }
            mlpTemporalPoints.clear();

#ifdef SAVE_TIMES
            std::chrono::steady_clock::time_point timeStartNewKF = std::chrono::steady_clock::now();
#endif
            bool bNeedKF = NeedNewKeyFrame();
#ifdef SAVE_TIMES
            std::chrono::steady_clock::time_point timeEndNewKF = std::chrono::steady_clock::now();

            mTime_NewKF_Dec = std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(timeEndNewKF - timeStartNewKF).count();
#endif



            // Check if we need to insert a new keyframe
            if(bNeedKF && (bOK|| (mState==RECENTLY_LOST && (mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO))))
                CreateNewKeyFrame();
            else if (lidar_owns_pose && lidar_pose_init && !bOK && mLidarObs.ok &&
                     mnMatchesInliers >= 10 && mCurrentFrame.N >= 100)
            {
                // A weak visual frame is still a usable keyframe, because the pose it
                // is stamped with comes from the registration (certified here by
                // mLidarObs.ok), not from the visual chain that just failed. Creating
                // it is what keeps the visual map growing along the trajectory --
                // "既然有正确的位姿视觉帧就可以继续生成视觉地图点" -- so later frames
                // have something to re-associate instead of the map decaying.
                // Spacing is enforced separately from NeedNewKeyFrame(), which cannot
                // fire here (its inlier ratios are exactly what failed).
                static const bool weak_kf_on = []() {
                    // OFF by default: this ORB-SLAM3 tree has no way to pin a
                    // keyframe in the bundle adjustment (no mnBAfixed), so a keyframe
                    // created from a nearly association-free frame is free to be moved
                    // arbitrarily by LocalBA. Measured with it ON
                    // (results/mono_cam): path 11363 / 102 / 762 m against a 36.10 m
                    // reference, one step of 5654 m -- the map was poisoned, not the
                    // pose stream (median step stayed at 2-3 cm). Turning it on is only
                    // meaningful together with keyframe pinning.
                    const char *e = getenv("ORB3_LIDAR_WEAK_KF");
                    return (e != nullptr) && (std::atoi(e) != 0);
                }();
                static const int weak_kf_gap = []() {
                    const char *e = getenv("ORB3_LIDAR_WEAK_KF_GAP");
                    return (e == nullptr) ? 5 : std::atoi(e);
                }();
                if (weak_kf_on && (int)mCurrentFrame.mnId - mnLastKeyFrameId >= weak_kf_gap)
                {
                    CreateNewKeyFrame();
                    ++mnWeakKeyFrames;
                }
            }

            // We allow points with high innovation (considererd outliers by the Huber Function)
            // pass to the new keyframe, so that bundle adjustment will finally decide
            // if they are outliers or not. We don't want next frame to estimate its position
            // with those points so we discard them in the frame. Only has effect if lastframe is tracked
            for(int i=0; i<mCurrentFrame.N;i++)
            {
                if(mCurrentFrame.mvpMapPoints[i] && mCurrentFrame.mvbOutlier[i])
                    mCurrentFrame.mvpMapPoints[i]=static_cast<MapPoint*>(NULL);
            }
        }

    // LiDAR rescue, before the state machine commits to a new map. The sweep
    // still observes this frame's pose even when the visual associations are
    // gone, so losing vision does not have to mean losing the map. It also
    // covers the dead zone where the state machine still says OK but the visual
    // pose is no longer trustworthy (inliers below ORB3_LIDAR_RESCUE_WEAK,
    // default 60): TrackLocalMap reports success down to ~10 inliers, so
    // neither LOST/RECENTLY_LOST nor the map-recovery guard in
    // UpdateLidarMapAndDiagnose() (which needs >100 inliers) could ever fire,
    // and the run died with the map frozen. ORB3_LIDAR_RESCUE=0 disables it.
    static const int rescue_weak_th = []() {
        const char *e = getenv("ORB3_LIDAR_RESCUE_WEAK");
        return (e == nullptr) ? 60 : std::atoi(e);
    }();
    const bool vis_weak = (mnMatchesInliers < rescue_weak_th);
    if ((mState == LOST || mState == RECENTLY_LOST || vis_weak) && TryRescueWithLidar())
    {
        mState = OK;
        bOK = true;
    }
    // Last line of defence for the same policy: with the LiDAR pose available the
    // world frame is never thrown away (see the demotion guard above).
    if (mState == LOST && lidar_owns_pose && lidar_pose_init && mbLidarTwbValid)
    {
        mState = OK;
        bOK = true;
        ++mnMapSwitchesAvoided;
    }

        // Reset if the camera get lost soon after initialization
        if(mState==LOST)
        {
            if(pCurrentMap->KeyFramesInMap()<=5)
            {
                if (ResetsAllowed()) mpSystem->ResetActiveMap();
        else std::cout << "[ NO-RESET ] suppressed ResetActiveMap()" << std::endl;
                return;
            }
            if ((mSensor == System::IMU_MONOCULAR) || (mSensor == System::IMU_STEREO))
                if (!pCurrentMap->isImuInitialized())
                {
                    Verbose::PrintMess("Track lost before IMU initialisation, reseting...", Verbose::VERBOSITY_QUIET);
                    if (ResetsAllowed()) mpSystem->ResetActiveMap();
        else std::cout << "[ NO-RESET ] suppressed ResetActiveMap()" << std::endl;
                    return;
                }

            CreateMapInAtlas();
        }

        if(!mCurrentFrame.mpReferenceKF)
            mCurrentFrame.mpReferenceKF = mpReferenceKF;

        mLastFrame = Frame(mCurrentFrame);
    }




    // LiDAR front-end: score the final pose and update the LiDAR local map
    if(mbHasLidarFrame && !mCurrentFrame.mTcw.empty())
        UpdateLidarMapAndDiagnose();

    if(mState==OK || mState==RECENTLY_LOST)
    {
        // Store frame pose information to retrieve the complete camera trajectory afterwards.
        if(!mCurrentFrame.mTcw.empty())
        {
            cv::Mat Tcr = mCurrentFrame.mTcw*mCurrentFrame.mpReferenceKF->GetPoseInverse();
            mlRelativeFramePoses.push_back(Tcr);
            mlpReferences.push_back(mCurrentFrame.mpReferenceKF);
            mlFrameTimes.push_back(mCurrentFrame.mTimeStamp);
            mlbLost.push_back(mState==LOST);
        }
        else
        {
            // This can happen if tracking is lost
            mlRelativeFramePoses.push_back(mlRelativeFramePoses.back());
            mlpReferences.push_back(mlpReferences.back());
            mlFrameTimes.push_back(mlFrameTimes.back());
            mlbLost.push_back(mState==LOST);
        }

    }
}


void Tracking::StereoInitialization()
{
    if(mCurrentFrame.N>500)
    {
        if (mSensor == System::IMU_STEREO)
        {
            if (!mCurrentFrame.mpImuPreintegrated || !mLastFrame.mpImuPreintegrated)
            {
                cout << "not IMU meas" << endl;
                return;
            }

            if (cv::norm(mCurrentFrame.mpImuPreintegratedFrame->avgA-mLastFrame.mpImuPreintegratedFrame->avgA)<0.5)
            {
                cout << cv::norm(mCurrentFrame.mpImuPreintegratedFrame->avgA) << endl;
                cout << "not enough acceleration" << endl;
                return;
            }

            if(mpImuPreintegratedFromLastKF)
                delete mpImuPreintegratedFromLastKF;

            mpImuPreintegratedFromLastKF = new IMU::Preintegrated(InitialBias(),*mpImuCalib);
            mCurrentFrame.mpImuPreintegrated = mpImuPreintegratedFromLastKF;
        }

        // Set Frame pose to the origin (In case of inertial SLAM to imu)
        if (mSensor == System::IMU_STEREO)
        {
            cv::Mat Rwb0 = mCurrentFrame.mImuCalib.Tcb.rowRange(0,3).colRange(0,3).clone();
            cv::Mat twb0 = mCurrentFrame.mImuCalib.Tcb.rowRange(0,3).col(3).clone();
            mCurrentFrame.SetImuPoseVelocity(Rwb0, twb0, cv::Mat::zeros(3,1,CV_32F));
        }
        else
            mCurrentFrame.SetPose(cv::Mat::eye(4,4,CV_32F));

        // Create KeyFrame
        KeyFrame* pKFini = new KeyFrame(mCurrentFrame,mpAtlas->GetCurrentMap(),mpKeyFrameDB);

        // Insert KeyFrame in the map
        mpAtlas->AddKeyFrame(pKFini);

        // Create MapPoints and asscoiate to KeyFrame
        if(!mpCamera2){
            for(int i=0; i<mCurrentFrame.N;i++)
            {
                float z = mCurrentFrame.mvDepth[i];
                if(z>0)
                {
                    cv::Mat x3D = mCurrentFrame.UnprojectStereo(i);
                    MapPoint* pNewMP = new MapPoint(x3D,pKFini,mpAtlas->GetCurrentMap());
                    pNewMP->AddObservation(pKFini,i);
                    pKFini->AddMapPoint(pNewMP,i);
                    pNewMP->ComputeDistinctiveDescriptors();
                    pNewMP->UpdateNormalAndDepth();
                    mpAtlas->AddMapPoint(pNewMP);

                    mCurrentFrame.mvpMapPoints[i]=pNewMP;
                }
            }
        } else{
            for(int i = 0; i < mCurrentFrame.Nleft; i++){
                int rightIndex = mCurrentFrame.mvLeftToRightMatch[i];
                if(rightIndex != -1){
                    cv::Mat x3D = mCurrentFrame.mvStereo3Dpoints[i];

                    MapPoint* pNewMP = new MapPoint(x3D,pKFini,mpAtlas->GetCurrentMap());

                    pNewMP->AddObservation(pKFini,i);
                    pNewMP->AddObservation(pKFini,rightIndex + mCurrentFrame.Nleft);

                    pKFini->AddMapPoint(pNewMP,i);
                    pKFini->AddMapPoint(pNewMP,rightIndex + mCurrentFrame.Nleft);

                    pNewMP->ComputeDistinctiveDescriptors();
                    pNewMP->UpdateNormalAndDepth();
                    mpAtlas->AddMapPoint(pNewMP);

                    mCurrentFrame.mvpMapPoints[i]=pNewMP;
                    mCurrentFrame.mvpMapPoints[rightIndex + mCurrentFrame.Nleft]=pNewMP;
                }
            }
        }

        Verbose::PrintMess("New Map created with " + to_string(mpAtlas->MapPointsInMap()) + " points", Verbose::VERBOSITY_QUIET);

        mpLocalMapper->InsertKeyFrame(pKFini);

        mLastFrame = Frame(mCurrentFrame);
        mnLastKeyFrameId=mCurrentFrame.mnId;
        AdoptAnchor(pKFini);
        mnLastRelocFrameId = mCurrentFrame.mnId;

        mvpLocalKeyFrames.push_back(pKFini);
        mvpLocalMapPoints=mpAtlas->GetAllMapPoints();
        mpReferenceKF = pKFini;
        mCurrentFrame.mpReferenceKF = pKFini;

        mpAtlas->SetReferenceMapPoints(mvpLocalMapPoints);

        mpAtlas->GetCurrentMap()->mvpKeyFrameOrigins.push_back(pKFini);

        mpMapDrawer->SetCurrentCameraPose(mCurrentFrame.mTcw);

        mState=OK;
    }
}


void Tracking::MonocularInitialization()
{

    if(!mpInitializer)
    {
        // Set Reference Frame
        if(mCurrentFrame.mvKeys.size()>100)
        {
            // LiDAR-aided init: metric depth for this frame's keypoints. There is no
            // pose yet and the body frame is the world frame, so Tcw = Tcb.
            FillLidarDepth();
            mvIniLidarDepth = mCurrentFrame.mvDepth;

            // Remember this frame's LiDAR body pose. The visual map is created in
            // this frame's camera frame (pKFini = identity by construction), while
            // the LiDAR channel works in its own world frame -- which is the frame
            // that must stay fixed, since that is the channel measured to be clean.
            // CreateInitialMapMonocular() therefore moves the visual map onto this
            // pose as soon as the map exists.
            mLidarTwbInitRef = mbLidarTwbValid ? mLidarTwb.clone() : cv::Mat();
            mbLidarTwbInitRefValid = mbLidarTwbValid;

            mInitialFrame = Frame(mCurrentFrame);
            mLastFrame = Frame(mCurrentFrame);
            mvbPrevMatched.resize(mCurrentFrame.mvKeysUn.size());
            for(size_t i=0; i<mCurrentFrame.mvKeysUn.size(); i++)
                mvbPrevMatched[i]=mCurrentFrame.mvKeysUn[i].pt;

            if(mpInitializer)
                delete mpInitializer;

            mpInitializer =  new Initializer(mCurrentFrame,1.0,200);

            fill(mvIniMatches.begin(),mvIniMatches.end(),-1);

            if (mSensor == System::IMU_MONOCULAR)
            {
                if(mpImuPreintegratedFromLastKF)
                {
                    delete mpImuPreintegratedFromLastKF;
                }
                mpImuPreintegratedFromLastKF = new IMU::Preintegrated(InitialBias(),*mpImuCalib);
                mCurrentFrame.mpImuPreintegrated = mpImuPreintegratedFromLastKF;

            }
            return;
        }
    }
    else
    {
        if (((int)mCurrentFrame.mvKeys.size()<=100)||((mSensor == System::IMU_MONOCULAR)&&(mLastFrame.mTimeStamp-mInitialFrame.mTimeStamp>1.0)))
        {
            delete mpInitializer;
            mpInitializer = static_cast<Initializer*>(NULL);
            fill(mvIniMatches.begin(),mvIniMatches.end(),-1);

            return;
        }

        // Find correspondences
        ORBmatcher matcher(0.9,true);
        int nmatches = matcher.SearchForInitialization(mInitialFrame,mCurrentFrame,mvbPrevMatched,mvIniMatches,100);

        // Check if there are enough correspondences
        if(nmatches<100)
        {
            delete mpInitializer;
            mpInitializer = static_cast<Initializer*>(NULL);
            fill(mvIniMatches.begin(),mvIniMatches.end(),-1);
            return;
        }

        cv::Mat Rcw; // Current Camera Rotation
        cv::Mat tcw; // Current Camera Translation
        vector<bool> vbTriangulated; // Triangulated Correspondences (mvIniMatches)

        if(mpCamera->ReconstructWithTwoViews(mInitialFrame.mvKeysUn,mCurrentFrame.mvKeysUn,mvIniMatches,Rcw,tcw,mvIniP3D,vbTriangulated))
        {
            for(size_t i=0, iend=mvIniMatches.size(); i<iend;i++)
            {
                if(mvIniMatches[i]>=0 && !vbTriangulated[i])
                {
                    mvIniMatches[i]=-1;
                    nmatches--;
                }
            }

            // Set Frame Poses
            mInitialFrame.SetPose(cv::Mat::eye(4,4,CV_32F));
            cv::Mat Tcw = cv::Mat::eye(4,4,CV_32F);
            Rcw.copyTo(Tcw.rowRange(0,3).colRange(0,3));
            tcw.copyTo(Tcw.rowRange(0,3).col(3));
            mCurrentFrame.SetPose(Tcw);

            // ---- LiDAR-aided metric scale (F1.5) -------------------------------
            // The two-view reconstruction is up to scale. The sweep already gives
            // the metric depth of the initial keypoints, so the ratio fixes the
            // scale *before* the map is created (and before the inertial init).
            mfLidarScale = -1.0; mfLidarScaleSpread = -1.0; mnLidarScaleSamples = 0;
            mbUseLidarInitScale = false;
            mfLidarInitMedianDepth = -1.f;
            {
                const char *env_scale = getenv("ORB3_LIDAR_INIT_SCALE");
                const bool use_scale = (env_scale == nullptr) || (atoi(env_scale) != 0);
                double s = -1.0, spread = -1.0;
                mnLidarScaleSamples = EstimateScaleFromLidar(mvIniMatches, mvIniP3D,
                                                             mvIniLidarDepth, s, spread);
                mfLidarScale = s;
                mfLidarScaleSpread = spread;
                if (use_scale && mnLidarScaleSamples >= 15 &&
                    s > 0.02 && s < 50.0 && spread >= 0.0 && spread < 0.35)
                    mbUseLidarInitScale = true;
                if (getenv("ORB3_LIDAR_INIT_SCALE_VERBOSE"))
                    std::cout << "LIDAR_INIT_SCALE samples=" << mnLidarScaleSamples
                              << " s=" << s << " spread=" << spread
                              << " applied=" << (mbUseLidarInitScale ? 1 : 0)
                              << std::endl;
            }

            CreateInitialMapMonocular();

            // Just for video
            // bStepByStep = true;
        }
    }
}



void Tracking::CreateInitialMapMonocular()
{
    // Create KeyFrames
    KeyFrame* pKFini = new KeyFrame(mInitialFrame,mpAtlas->GetCurrentMap(),mpKeyFrameDB);
    KeyFrame* pKFcur = new KeyFrame(mCurrentFrame,mpAtlas->GetCurrentMap(),mpKeyFrameDB);

    if(mSensor == System::IMU_MONOCULAR)
        pKFini->mpImuPreintegrated = (IMU::Preintegrated*)(NULL);


    pKFini->ComputeBoW();
    pKFcur->ComputeBoW();

    // Insert KFs in the map
    mpAtlas->AddKeyFrame(pKFini);
    mpAtlas->AddKeyFrame(pKFcur);

    for(size_t i=0; i<mvIniMatches.size();i++)
    {
        if(mvIniMatches[i]<0)
            continue;

        //Create MapPoint.
        cv::Mat worldPos(mvIniP3D[i]);
        MapPoint* pMP = new MapPoint(worldPos,pKFcur,mpAtlas->GetCurrentMap());

        pKFini->AddMapPoint(pMP,i);
        pKFcur->AddMapPoint(pMP,mvIniMatches[i]);

        pMP->AddObservation(pKFini,i);
        pMP->AddObservation(pKFcur,mvIniMatches[i]);

        pMP->ComputeDistinctiveDescriptors();
        pMP->UpdateNormalAndDepth();

        //Fill Current Frame structure
        mCurrentFrame.mvpMapPoints[mvIniMatches[i]] = pMP;
        mCurrentFrame.mvbOutlier[mvIniMatches[i]] = false;

        //Add to Map
        mpAtlas->AddMapPoint(pMP);
    }


    // Update Connections
    pKFini->UpdateConnections();
    pKFcur->UpdateConnections();

    std::set<MapPoint*> sMPs;
    sMPs = pKFini->GetMapPoints();

    // Bundle Adjustment
    Verbose::PrintMess("New Map created with " + to_string(mpAtlas->MapPointsInMap()) + " points", Verbose::VERBOSITY_QUIET);
    Optimizer::GlobalBundleAdjustemnt(mpAtlas->GetCurrentMap(),20);

    pKFcur->PrintPointDistribution();

    float medianDepth = pKFini->ComputeSceneMedianDepth(2);
    float invMedianDepth;
    bool metric_from_sweep = false;   // the map below is already in metres
    // MONOCULAR is included deliberately: the monocular architecture is "vision
    // triangulates, the LiDAR channel owns the pose and the metric scale", so the
    // sweep's depth is the only metric information in the run. Without this branch
    // the initial map is normalised to a median depth of 1.0, i.e. an arbitrary
    // scale: measured (results/mono_v2) the pose stream was 1180 frames long and
    // smooth but moved 16.4 m / 11.3 m over a 36.1 m reference, with a median step
    // of 0.37-0.41 cm against 2.96 cm (ratio 0.12-0.14) -- a wrong scale, not a
    // wrong shape. FillLidarDepth() previously returned 0 in a monocular run
    // because IMU::Calib was never built, so this branch could not have helped
    // before the Tbc fix above.
    if(mSensor == System::IMU_MONOCULAR || mSensor == System::MONOCULAR)
    {
        // Prefer the metric scale from the LiDAR sweep; the 4.0/medianDepth
        // heuristic is only a fallback when the sweep cannot fix the scale.
        invMedianDepth = 4.0f/medianDepth;
        if(mbUseLidarInitScale && mfLidarScale > 0.0 && medianDepth > 1e-3f)
        {
            const float medMetric = medianDepth*(float)mfLidarScale;
            if(medMetric > 0.3f && medMetric < 80.f)
            {
                invMedianDepth = (float)mfLidarScale;
                mfLidarInitMedianDepth = medMetric;
                mnLidarScaleApplied++;
                metric_from_sweep = true;
                // the map below is metric: the inertial initialization must keep
                // the scale fixed instead of estimating it again
                mpLocalMapper->SetLidarMetricScale(true);
                if(getenv("ORB3_LIDAR_INIT_SCALE_VERBOSE"))
                    std::cout << "LIDAR_INIT_SCALE used: scale=" << invMedianDepth
                              << " median_depth_metric=" << medMetric
                              << " m (samples " << mnLidarScaleSamples
                              << ", spread " << mfLidarScaleSpread << ")" << std::endl;
            }
            else if(getenv("ORB3_LIDAR_INIT_SCALE_VERBOSE"))
                std::cout << "LIDAR_INIT_SCALE rejected: implausible median depth "
                          << medMetric << " m" << std::endl;
        }
        mbUseLidarInitScale = false;
    }
    else
        invMedianDepth = 1.0f/medianDepth;

    if(medianDepth<0 || pKFcur->TrackedMapPoints(1)<50) // TODO Check, originally 100 tracks
    {
        Verbose::PrintMess("Wrong initialization, reseting...", Verbose::VERBOSITY_NORMAL);
        if (ResetsAllowed()) mpSystem->ResetActiveMap();
        else std::cout << "[ NO-RESET ] suppressed ResetActiveMap()" << std::endl;
        return;
    }

    // Scale initial baseline
    cv::Mat Tc2w = pKFcur->GetPose();
    Tc2w.col(3).rowRange(0,3) = Tc2w.col(3).rowRange(0,3)*invMedianDepth;
    pKFcur->SetPose(Tc2w);

    // Scale points
    vector<MapPoint*> vpAllMapPoints = pKFini->GetMapPointMatches();
    for(size_t iMP=0; iMP<vpAllMapPoints.size(); iMP++)
    {
        if(vpAllMapPoints[iMP])
        {
            MapPoint* pMP = vpAllMapPoints[iMP];
            pMP->SetWorldPos(pMP->GetWorldPos()*invMedianDepth);
            pMP->UpdateNormalAndDepth();
        }
    }

    // ---- express the LiDAR channel in the VISUAL world frame ---------------
    // The camera frame is the reference: every pose this system reports is a
    // camera pose, the visual map defines that frame, and the LiDAR is one more
    // observation expressed in it. So the LiDAR voxel map and the LiDAR pose chain
    // are moved into the visual world frame once, here, at the moment the visual
    // frame first exists -- and never again (nothing below re-initialises).
    // Before this point the LiDAR channel ran in its own bootstrap frame (first
    // sweep = origin); after it, every LiDAR-derived pose is directly comparable
    // with Tcw, which is what lets the LiDAR pose be the initial value of the state
    // without any per-frame bridging.
    //
    // Two measurements decided the form of the transform:
    //  * the scale must come from the sweep, not from the initialisation pair: the
    //    pair baseline is 2.5-10 cm on this sequence, so a two-point scale estimate
    //    is noise (measured s = 0.24 / 0.27 / 0.56, one run's path came out at
    //    0.51x the reference). When the map is metric already, this is rigid.
    //  * it must be applied to the whole LiDAR channel state (map + stored pose),
    //    because that state is the seed of every later frame.
    {
        static const bool lidar_own_pose = []() {
            const char *e = getenv("ORB3_LIDAR_OWN_POSE");
            return (e == nullptr) ? 1 : std::atoi(e);
        }();
        if (lidar_own_pose && !mpAtlas->isInertial() && mbLidarTwbInitRefValid && mbLidarTwbValid)
        {
            const cv::Mat Rv_a = pKFini->GetImuRotation();
            const cv::Mat tv_a = pKFini->GetImuPosition();
            const cv::Mat Rl_a = mLidarTwbInitRef.rowRange(0, 3).colRange(0, 3);
            const cv::Mat tl_a = mLidarTwbInitRef.rowRange(0, 3).col(3);
            if (Rv_a.rows == 3 && tv_a.rows == 3 && Rl_a.rows == 3 && tl_a.rows == 3)
            {
                double s = 1.0;
                if (!metric_from_sweep)
                {
                    const cv::Mat tv_b = pKFcur->GetImuPosition();
                    const cv::Mat tl_b = mLidarTwb.rowRange(0, 3).col(3);
                    const double d_vis = (tv_b.rows == 3) ? cv::norm(tv_b - tv_a) : 0.0;
                    const double d_lid = cv::norm(tl_b - tl_a);
                    if (d_vis > 0.30 && d_lid > 0.05)
                    {
                        const double s_est = d_lid / d_vis;
                        if (s_est > 0.2 && s_est < 5.0) s = s_est;
                    }
                }
                const cv::Mat R = Rv_a * Rl_a.t();          // LiDAR world -> visual world
                const cv::Mat t = tv_a - s * (R * tl_a);    // initial pose maps exactly

                // same convention as Map::ApplyScaledRotation / LidarMap::transform:
                // p' = s*R*p + t
                auto move_Twb = [&](cv::Mat &Twb) {
                    if (Twb.rows != 4 || Twb.cols != 4) return;
                    const cv::Mat R0 = Twb.rowRange(0, 3).colRange(0, 3);
                    const cv::Mat t0 = Twb.rowRange(0, 3).col(3);
                    cv::Mat out = cv::Mat::eye(4, 4, CV_32F);
                    cv::Mat Rn = R * R0;
                    cv::Mat tn = s * (R * t0) + t;
                    Rn.copyTo(out.rowRange(0, 3).colRange(0, 3));
                    tn.copyTo(out.rowRange(0, 3).col(3));
                    Twb = out;
                };
                Eigen::Matrix3d Re;
                Eigen::Vector3d te;
                for (int i = 0; i < 3; ++i)
                {
                    te(i) = t.at<float>(i);
                    for (int j = 0; j < 3; ++j) Re(i, j) = R.at<float>(i, j);
                }
                if (mpLidarMap) mpLidarMap->transform(Re, te, s);
                move_Twb(mLidarTwb);
                move_Twb(mLidarTwbInitRef);
                // the plausibility baseline in UpdateLidarMapAndDiagnose() is a
                // distance between two poses; it is meaningless across a frame change
                mfHavePrevLidarPose = false;
                mPrevImuPosCached.release();
                mPrevtcwb.release();
                std::cout << "[ LiDAR-FRAME ] LiDAR map + pose chain re-expressed in the visual "
                             "world frame: s="
                          << std::fixed << std::setprecision(4) << s
                          << (metric_from_sweep ? " (metric from sweep)" : " (baseline estimate)")
                          << "  voxels=" << (mpLidarMap ? mpLidarMap->voxelCount() : 0)
                          << std::endl;
            }
        }
    }

    if (mSensor == System::IMU_MONOCULAR)
    {
        pKFcur->mPrevKF = pKFini;
        pKFini->mNextKF = pKFcur;
        pKFcur->mpImuPreintegrated = mpImuPreintegratedFromLastKF;

        mpImuPreintegratedFromLastKF = new IMU::Preintegrated(pKFcur->mpImuPreintegrated->GetUpdatedBias(),pKFcur->mImuCalib);
    }


    mpLocalMapper->InsertKeyFrame(pKFini);
    mpLocalMapper->InsertKeyFrame(pKFcur);
    mpLocalMapper->mFirstTs=pKFcur->mTimeStamp;

    mCurrentFrame.SetPose(pKFcur->GetPose());
    mnLastKeyFrameId=mCurrentFrame.mnId;
    AdoptAnchor(pKFcur);
    mnLastRelocFrameId = mInitialFrame.mnId;

    mvpLocalKeyFrames.push_back(pKFcur);
    mvpLocalKeyFrames.push_back(pKFini);
    mvpLocalMapPoints=mpAtlas->GetAllMapPoints();
    mpReferenceKF = pKFcur;
    mCurrentFrame.mpReferenceKF = pKFcur;

    // Compute here initial velocity
    vector<KeyFrame*> vKFs = mpAtlas->GetAllKeyFrames();

    cv::Mat deltaT = vKFs.back()->GetPose()*vKFs.front()->GetPoseInverse();
    mVelocity = cv::Mat();
    Eigen::Vector3d phi = LogSO3(Converter::toMatrix3d(deltaT.rowRange(0,3).colRange(0,3)));


    double aux = (mCurrentFrame.mTimeStamp-mLastFrame.mTimeStamp)/(mCurrentFrame.mTimeStamp-mInitialFrame.mTimeStamp);
    phi *= aux;

    mLastFrame = Frame(mCurrentFrame);

    mpAtlas->SetReferenceMapPoints(mvpLocalMapPoints);

    mpMapDrawer->SetCurrentCameraPose(pKFcur->GetPose());

    mpAtlas->GetCurrentMap()->mvpKeyFrameOrigins.push_back(pKFini);

    mState=OK;

    initID = pKFcur->mnId;
}


void Tracking::CreateMapInAtlas()
{
    if(mpLocalMapper)
        mpLocalMapper->SetLidarMetricScale(false);
    mnLastInitFrameId = mCurrentFrame.mnId;
    mpAtlas->CreateNewMap();
    if (mSensor==System::IMU_STEREO || mSensor == System::IMU_MONOCULAR)
        mpAtlas->SetInertialSensor();
    mbSetInit=false;

    mnInitialFrameId = mCurrentFrame.mnId+1;
    mState = NO_IMAGES_YET;

    // Restart the variable with information about the last KF
    mVelocity = cv::Mat();
    mnLastRelocFrameId = mnLastInitFrameId; // The last relocation KF_id is the current id, because it is the new starting point for new map
    Verbose::PrintMess("First frame id in map: " + to_string(mnLastInitFrameId+1), Verbose::VERBOSITY_NORMAL);
    mbVO = false; // Init value for know if there are enough MapPoints in the last KF
    if(mSensor == System::MONOCULAR || mSensor == System::IMU_MONOCULAR)
    {
        if(mpInitializer)
            delete mpInitializer;
        mpInitializer = static_cast<Initializer*>(NULL);
    }

    if((mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO ) && mpImuPreintegratedFromLastKF)
    {
        delete mpImuPreintegratedFromLastKF;
        mpImuPreintegratedFromLastKF = new IMU::Preintegrated(InitialBias(),*mpImuCalib);
    }

    if(mpLastKeyFrame)
        ReleaseAnchor();

    if(mpReferenceKF)
        mpReferenceKF = static_cast<KeyFrame*>(NULL);

    mLastFrame = Frame();
    mCurrentFrame = Frame();
    mvIniMatches.clear();

    mbCreatedMap = true;

}

void Tracking::CheckReplacedInLastFrame()
{
    for(int i =0; i<mLastFrame.N; i++)
    {
        MapPoint* pMP = mLastFrame.mvpMapPoints[i];

        if(pMP)
        {
            MapPoint* pRep = pMP->GetReplaced();
            if(pRep)
            {
                mLastFrame.mvpMapPoints[i] = pRep;
            }
        }
    }
}


bool Tracking::TrackReferenceKeyFrame()
{
    // Compute Bag of Words vector
    mCurrentFrame.ComputeBoW();

    // We perform first an ORB matching with the reference keyframe
    // If enough matches are found we setup a PnP solver
    ORBmatcher matcher(0.7,true);
    vector<MapPoint*> vpMapPointMatches;

    int nmatches = matcher.SearchByBoW(mpReferenceKF,mCurrentFrame,vpMapPointMatches);

    if(nmatches<15)
    {
        cout << "TRACK_REF_KF: Less than 15 matches!!\n";
        return false;
    }

    mCurrentFrame.mvpMapPoints = vpMapPointMatches;
    // The pose of the previous frame is only a fallback. When the LiDAR channel
    // already produced this frame's pose (mbPoseFromLidarThisFrame), that pose is
    // the observation of *this* instant -- keeping the old one would silently make
    // the initial value one frame old again, which is the whole thing being fixed.
    if (!mbPoseFromLidarThisFrame)
        mCurrentFrame.SetPose(mLastFrame.mTcw);

    //mCurrentFrame.PrintPointDistribution();


    // cout << " TrackReferenceKeyFrame mLastFrame.mTcw:  " << mLastFrame.mTcw << endl;
    Optimizer::PoseOptimization(&mCurrentFrame);

    // Discard outliers
    int nmatchesMap = 0;
    for(int i =0; i<mCurrentFrame.N; i++)
    {
        //if(i >= mCurrentFrame.Nleft) break;
        if(mCurrentFrame.mvpMapPoints[i])
        {
            if(mCurrentFrame.mvbOutlier[i])
            {
                MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];

                mCurrentFrame.mvpMapPoints[i]=static_cast<MapPoint*>(NULL);
                mCurrentFrame.mvbOutlier[i]=false;
                if(i < mCurrentFrame.Nleft){
                    pMP->mbTrackInView = false;
                }
                else{
                    pMP->mbTrackInViewR = false;
                }
                pMP->mbTrackInView = false;
                pMP->mnLastFrameSeen = mCurrentFrame.mnId;
                nmatches--;
            }
            else if(mCurrentFrame.mvpMapPoints[i]->Observations()>0)
                nmatchesMap++;
        }
    }

    // TODO check these conditions
    if (mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO)
        return true;
    else
        return nmatchesMap>=10;
}

void Tracking::UpdateLastFrame()
{
    // Update pose according to reference keyframe
    KeyFrame* pRef = mLastFrame.mpReferenceKF;
    cv::Mat Tlr = mlRelativeFramePoses.back();
    mLastFrame.SetPose(Tlr*pRef->GetPose());

    if(mnLastKeyFrameId==mLastFrame.mnId || mSensor==System::MONOCULAR || mSensor==System::IMU_MONOCULAR || !mbOnlyTracking)
        return;

    // Create "visual odometry" MapPoints
    // We sort points according to their measured depth by the stereo/RGB-D sensor
    vector<pair<float,int> > vDepthIdx;
    vDepthIdx.reserve(mLastFrame.N);
    for(int i=0; i<mLastFrame.N;i++)
    {
        float z = mLastFrame.mvDepth[i];
        if(z>0)
        {
            vDepthIdx.push_back(make_pair(z,i));
        }
    }

    if(vDepthIdx.empty())
        return;

    sort(vDepthIdx.begin(),vDepthIdx.end());

    // We insert all close points (depth<mThDepth)
    // If less than 100 close points, we insert the 100 closest ones.
    int nPoints = 0;
    for(size_t j=0; j<vDepthIdx.size();j++)
    {
        int i = vDepthIdx[j].second;

        bool bCreateNew = false;

        MapPoint* pMP = mLastFrame.mvpMapPoints[i];
        if(!pMP)
            bCreateNew = true;
        else if(pMP->Observations()<1)
        {
            bCreateNew = true;
        }

        if(bCreateNew)
        {
            cv::Mat x3D = mLastFrame.UnprojectStereo(i);
            MapPoint* pNewMP = new MapPoint(x3D,mpAtlas->GetCurrentMap(),&mLastFrame,i);

            mLastFrame.mvpMapPoints[i]=pNewMP;

            mlpTemporalPoints.push_back(pNewMP);
            nPoints++;
        }
        else
        {
            nPoints++;
        }

        if(vDepthIdx[j].first>mThDepth && nPoints>100)
        {
            break;
        }
    }
}

bool Tracking::TrackWithMotionModel()
{
    ORBmatcher matcher(0.9,true);

    // Update last frame pose according to its reference keyframe
    // Create "visual odometry" points if in Localization Mode
    UpdateLastFrame();



    if (mpAtlas->isImuInitialized() && (mCurrentFrame.mnId>mnLastRelocFrameId+mnFramesToResetIMU))
    {
        // Predict ste with IMU if it is initialized and it doesnt need reset
        PredictStateIMU();
        return true;
    }
    else
    {
        mCurrentFrame.SetPose(mVelocity*mLastFrame.mTcw);
    }


    fill(mCurrentFrame.mvpMapPoints.begin(),mCurrentFrame.mvpMapPoints.end(),static_cast<MapPoint*>(NULL));

    // Project points seen in previous frame
    int th;

    if(mSensor==System::STEREO)
        th=7;
    else
        th=15;

    int nmatches = matcher.SearchByProjection(mCurrentFrame,mLastFrame,th,mSensor==System::MONOCULAR || mSensor==System::IMU_MONOCULAR);

    // If few matches, uses a wider window search
    if(nmatches<20)
    {
        Verbose::PrintMess("Not enough matches, wider window search!!", Verbose::VERBOSITY_NORMAL);
        fill(mCurrentFrame.mvpMapPoints.begin(),mCurrentFrame.mvpMapPoints.end(),static_cast<MapPoint*>(NULL));

        nmatches = matcher.SearchByProjection(mCurrentFrame,mLastFrame,2*th,mSensor==System::MONOCULAR || mSensor==System::IMU_MONOCULAR);
        Verbose::PrintMess("Matches with wider search: " + to_string(nmatches), Verbose::VERBOSITY_NORMAL);

    }

    if(nmatches<20)
    {
        Verbose::PrintMess("Not enough matches!!", Verbose::VERBOSITY_NORMAL);
        if (mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO)
            return true;
        else
            return false;
    }

    // Optimize frame pose with all matches
    Optimizer::PoseOptimization(&mCurrentFrame);

    // Discard outliers
    int nmatchesMap = 0;
    for(int i =0; i<mCurrentFrame.N; i++)
    {
        if(mCurrentFrame.mvpMapPoints[i])
        {
            if(mCurrentFrame.mvbOutlier[i])
            {
                MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];

                mCurrentFrame.mvpMapPoints[i]=static_cast<MapPoint*>(NULL);
                mCurrentFrame.mvbOutlier[i]=false;
                if(i < mCurrentFrame.Nleft){
                    pMP->mbTrackInView = false;
                }
                else{
                    pMP->mbTrackInViewR = false;
                }
                pMP->mnLastFrameSeen = mCurrentFrame.mnId;
                nmatches--;
            }
            else if(mCurrentFrame.mvpMapPoints[i]->Observations()>0)
                nmatchesMap++;
        }
    }

    if(mbOnlyTracking)
    {
        mbVO = nmatchesMap<10;
        return nmatches>20;
    }

    if (mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO)
        return true;
    else
        return nmatchesMap>=10;
}

bool Tracking::TrackLocalMap()
{

    // We have an estimation of the camera pose and some map points tracked in the frame.
    // We retrieve the local map and try to find matches to points in the local map.
    mTrackedFr++;

    UpdateLocalMap();
    SearchLocalPoints();

    // [PNP-RESOLVE] OV2SLAM-style prior-free re-solve of the frame pose.
    //
    // OV2SLAM's front-end never lets a prior decide the pose: every frame it runs an
    // absolute-pose RANSAC (OpenGV P3P/LMeds, dop3p:1 -- every frame, not on demand)
    // on the 2D-3D correspondences and only THEN refines that result (ceresPnP).
    // ORB-SLAM3 does the opposite -- the refinement below starts FROM the prior pose
    // (PredictStateIMU()'s output once the IMU is initialised, the constant-velocity
    // pose otherwise), so a bad prior poisons the whole update: the correspondences
    // were searched in a window centred on that prior (th=2 px once the IMU is
    // initialised, see SearchLocalPoints) and the Huber refinement starts from the
    // wrong place.
    //
    // MLPnP needs NO initial guess and ORB-SLAM3 already ships it -- it is exactly
    // what Relocalization() uses. So: solve from the correspondences, then let the
    // existing refinement polish the result.
    //
    // ORB3_PNP_RESOLVE=1 enables it. Off by default (A/B knob).
    {
        static const bool mbPnpResolve = []() {
            const char *e = getenv("ORB3_PNP_RESOLVE");
            return (e != nullptr) && (std::atoi(e) != 0);
        }();
        static long nPnpResolveUsed = 0;
        if(mbPnpResolve)
        {
            int nMP = 0;
            for(int i = 0; i < mCurrentFrame.N; i++)
                if(mCurrentFrame.mvpMapPoints[i])
                    ++nMP;
            if(nMP >= 10)
            {
                MLPnPsolver solver(mCurrentFrame, mCurrentFrame.mvpMapPoints);
                solver.SetRansacParameters(0.99, 10, 300, 6, 0.5, 5.991);
                bool bNoMore = false;
                vector<bool> vbInliers;
                int nInliers = 0;
                cv::Mat TcwPnp = solver.iterate(50, bNoMore, vbInliers, nInliers);
                if(!TcwPnp.empty() && TcwPnp.rows == 4 && TcwPnp.cols == 4
                   && cv::checkRange(TcwPnp) && nInliers >= 10)
                {
                    mCurrentFrame.SetPose(TcwPnp);       // also calls UpdatePoseMatrices()
                    if(++nPnpResolveUsed % 50 == 0)
                        cout << "[PNP-RESOLVE] frame " << mCurrentFrame.mnId
                             << ": prior-free MLPnP pose from " << nInliers << "/" << nMP
                             << " correspondences (used " << nPnpResolveUsed << "x)" << endl;
                }
            }
        }
    }

    // TOO check outliers before PO
    int aux1 = 0, aux2=0;
    for(int i=0; i<mCurrentFrame.N; i++)
        if( mCurrentFrame.mvpMapPoints[i])
        {
            aux1++;
            if(mCurrentFrame.mvbOutlier[i])
                aux2++;
        }

    int inliers;
    if (!mpAtlas->isImuInitialized())
        Optimizer::PoseOptimization(&mCurrentFrame);
    else
    {
        if(mCurrentFrame.mnId<=mnLastRelocFrameId+mnFramesToResetIMU)
        {
            Verbose::PrintMess("TLM: PoseOptimization ", Verbose::VERBOSITY_DEBUG);
            Optimizer::PoseOptimization(&mCurrentFrame);
        }
        else
        {
            // if(!mbMapUpdated && mState == OK) //  && (mnMatchesInliers>30))
            if(!mbMapUpdated) //  && (mnMatchesInliers>30))
            {
                Verbose::PrintMess("TLM: PoseInertialOptimizationLastFrame ", Verbose::VERBOSITY_DEBUG);
                inliers = Optimizer::PoseInertialOptimizationLastFrame(&mCurrentFrame); // , !mpLastKeyFrame->GetMap()->GetIniertialBA1());
            }
            else
            {
                Verbose::PrintMess("TLM: PoseInertialOptimizationLastKeyFrame ", Verbose::VERBOSITY_DEBUG);
                inliers = Optimizer::PoseInertialOptimizationLastKeyFrame(&mCurrentFrame); // , !mpLastKeyFrame->GetMap()->GetIniertialBA1());
            }
        }
    }

    // ---- pose plausibility guard -------------------------------------------
    // The per-frame pose optimisation occasionally converges to a pose that is
    // physically impossible for this platform, and that single frame is what
    // destroys the run: measured on CBD_Building_01 the median step of every run
    // (including the bad ones) is 3.66-3.76 cm against a ground truth of
    // 2.96-3.30 cm, i.e. the bulk of the trajectory already matches GT, while
    // the error sits in a ~10 % tail whose single-frame steps reach 3-57 m.
    // Reference bound: FAST-LIVO2 running LiDAR-only on this very sequence never
    // moves more than 8.01 cm between frames (33.16 m path, 0 jumps > 1 m,
    // 1.4 cm ATE). A pose that disagrees with the inertial prediction by more
    // than ORB3_POSE_GUARD_STEP (default 0.35 m = ~4x that bound) is rejected and
    // the prediction is kept; the frame then simply counts as poorly supported
    // instead of poisoning the map and the state machine.
    // ORB3_POSE_GUARD=0 disables the guard.
    // [GUARD-STEREO-FIX] The guard is an INERTIAL guard: it compares the solved pose
    // against the IMU prediction via Frame::GetImuRotation(), which is
    // mRwc*mImuCalib.Tcb.rowRange(0,3).colRange(0,3). In pure STEREO/RGBD/MONOCULAR
    // (no IMU) mImuCalib.Tcb is an EMPTY cv::Mat, so rowRange(0,3) throws
    //   cv::Exception: (-215:Assertion failed) m.dims >= 2 in function 'Mat'
    // .../Frame::GetImuRotation() <- Tracking::TrackLocalMap() <- Tracking::Track()
    // and the example dies with SIGABRT right after map initialisation
    // (verified by gdb on Examples/Stereo/stereo_tum_vi, corridor4).
    // Restrict it to the inertial modes.
    {
        static const bool guard_on = []() {
            const char *e = getenv("ORB3_POSE_GUARD");
            return (e == nullptr) ? 1 : std::atoi(e);
        }();
        const bool guard_inertial = (mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO);
        static const double max_step = []() {
            const char *e = getenv("ORB3_POSE_GUARD_STEP");
            return (e == nullptr) ? 0.35 : std::atof(e);
        }();
        static const double max_deg = []() {
            const char *e = getenv("ORB3_POSE_GUARD_DEG");
            return (e == nullptr) ? 15.0 : std::atof(e);
        }();
        if (guard_on && guard_inertial && max_step > 0.0 && !mCurrentFrame.mTcw.empty())
        {
            cv::Mat Rpred, tpred;
            if (!mCurrentFrame.mPredRwb.empty() && !mCurrentFrame.mPredtwb.empty())
            {
                Rpred = mCurrentFrame.mPredRwb;
                tpred = mCurrentFrame.mPredtwb;
            }
            else if (!mLastFrame.mTcw.empty())
            {
                Rpred = mLastFrame.GetImuRotation();
                tpred = mLastFrame.GetImuPosition();
            }
            if (!Rpred.empty() && !tpred.empty())
            {
                const cv::Mat Rcur = mCurrentFrame.GetImuRotation();
                const cv::Mat tcur = mCurrentFrame.GetImuPosition();
                const double dpos = cv::norm(tcur - tpred);
                const cv::Mat dR = (Rcur * Rpred.t()).t() * Rcur * Rpred.t();
                const double c = std::max(-1.0, std::min(1.0, 0.5 * (cv::trace(dR)[0] - 1.0)));
                const double dth = std::acos(c) * 180.0 / M_PI;
                if (dpos > max_step || dth > max_deg)
                {
                    cv::Mat Vw = mCurrentFrame.mVw;
                    if (Vw.rows != 3) Vw = cv::Mat(3, 1, CV_32F, cv::Scalar(0));
                    mCurrentFrame.SetImuPoseVelocity(Rpred, tpred, Vw);
                    ++mnPoseGuardTrips;
                }
            }
        }
    }

    aux1 = 0, aux2 = 0;
    for(int i=0; i<mCurrentFrame.N; i++)
        if( mCurrentFrame.mvpMapPoints[i])
        {
            aux1++;
            if(mCurrentFrame.mvbOutlier[i])
                aux2++;
        }

    mnMatchesInliers = 0;

    // Update MapPoints Statistics
    for(int i=0; i<mCurrentFrame.N; i++)
    {
        if(mCurrentFrame.mvpMapPoints[i])
        {
            if(!mCurrentFrame.mvbOutlier[i])
            {
                mCurrentFrame.mvpMapPoints[i]->IncreaseFound();
                if(!mbOnlyTracking)
                {
                    if(mCurrentFrame.mvpMapPoints[i]->Observations()>0)
                        mnMatchesInliers++;
                }
                else
                    mnMatchesInliers++;
            }
            else if(mSensor==System::STEREO)
                mCurrentFrame.mvpMapPoints[i] = static_cast<MapPoint*>(NULL);
        }
    }

    // Decide if the tracking was succesful
    // More restrictive if there was a relocalization recently
    mpLocalMapper->mnMatchesInliers=mnMatchesInliers;
    if(mCurrentFrame.mnId<mnLastRelocFrameId+mMaxFrames && mnMatchesInliers<50)
        return false;

    if((mnMatchesInliers>10)&&(mState==RECENTLY_LOST))
        return true;


    if (mSensor == System::IMU_MONOCULAR)
    {
        if(mnMatchesInliers<15)
        {
            return false;
        }
        else
            return true;
    }
    else if (mSensor == System::IMU_STEREO)
    {
        if(mnMatchesInliers<15)
        {
            return false;
        }
        else
            return true;
    }
    else
    {
        if(mnMatchesInliers<30)
            return false;
        else
            return true;
    }
}

bool Tracking::NeedNewKeyFrame()
{
    // ---- minimum keyframe interval -----------------------------------------
    // Measured: 488 keyframes over 1076 frames, i.e. one every 2.2 frames, while
    // mMaxFrames (= fps) allows one every 10. The thrash comes from the
    // inlier-ratio criteria (c1b/c2) firing on a fluctuating inlier count, not
    // from the time criterion. Every keyframe is a chance for the prediction
    // anchor to be re-adopted and for LocalInertialBA to move it, and the only
    // remaining jumps were traced to exactly that (PLAN_IESKF.md 1.38/1.43).
    // Reducing the number of keyframes reduces the number of chances.
    // ORB3_MIN_KF_GAP=0 restores the original behaviour.
    static const int min_kf_gap = []() {
        const char *e = getenv("ORB3_MIN_KF_GAP");
        return (e == nullptr) ? 3 : std::atoi(e);
    }();
    if (min_kf_gap > 0 &&
        (mCurrentFrame.mnId - mnLastKeyFrameId) < (unsigned long)min_kf_gap)
        return false;

    if(((mSensor == System::IMU_MONOCULAR) || (mSensor == System::IMU_STEREO)) && !mpAtlas->GetCurrentMap()->isImuInitialized())
    {
        if (mSensor == System::IMU_MONOCULAR && (mCurrentFrame.mTimeStamp-mpLastKeyFrame->mTimeStamp)>=0.25)
            return true;
        else if (mSensor == System::IMU_STEREO && (mCurrentFrame.mTimeStamp-mpLastKeyFrame->mTimeStamp)>=0.25)
            return true;
        else
            return false;
    }

    if(mbOnlyTracking)
        return false;

    // If Local Mapping is freezed by a Loop Closure do not insert keyframes
    if(mpLocalMapper->isStopped() || mpLocalMapper->stopRequested())
    {
        return false;
    }

    // Return false if IMU is initialazing
    if (mpLocalMapper->IsInitializing())
        return false;
    const int nKFs = mpAtlas->KeyFramesInMap();

    // Do not insert keyframes if not enough frames have passed from last relocalisation
    if(mCurrentFrame.mnId<mnLastRelocFrameId+mMaxFrames && nKFs>mMaxFrames)
    {
        return false;
    }

    // Tracked MapPoints in the reference keyframe
    int nMinObs = 3;
    if(nKFs<=2)
        nMinObs=2;
    int nRefMatches = mpReferenceKF->TrackedMapPoints(nMinObs);

    // Local Mapping accept keyframes?
    bool bLocalMappingIdle = mpLocalMapper->AcceptKeyFrames();

    // Check how many "close" points are being tracked and how many could be potentially created.
    int nNonTrackedClose = 0;
    int nTrackedClose= 0;

    if(mSensor!=System::MONOCULAR && mSensor!=System::IMU_MONOCULAR)
    {
        int N = (mCurrentFrame.Nleft == -1) ? mCurrentFrame.N : mCurrentFrame.Nleft;
        for(int i =0; i<N; i++)
        {
            if(mCurrentFrame.mvDepth[i]>0 && mCurrentFrame.mvDepth[i]<mThDepth)
            {
                if(mCurrentFrame.mvpMapPoints[i] && !mCurrentFrame.mvbOutlier[i])
                    nTrackedClose++;
                else
                    nNonTrackedClose++;

            }
        }
    }

    bool bNeedToInsertClose;
    bNeedToInsertClose = (nTrackedClose<100) && (nNonTrackedClose>70);

    // Thresholds
    float thRefRatio = 0.75f;
    if(nKFs<2)
        thRefRatio = 0.4f;

    if(mSensor==System::MONOCULAR)
        thRefRatio = 0.9f;

    if(mpCamera2) thRefRatio = 0.75f;

    if(mSensor==System::IMU_MONOCULAR)
    {
        if(mnMatchesInliers>350) // Points tracked from the local map
            thRefRatio = 0.75f;
        else
            thRefRatio = 0.90f;
    }

    // Condition 1a: More than "MaxFrames" have passed from last keyframe insertion
    const bool c1a = mCurrentFrame.mnId>=mnLastKeyFrameId+mMaxFrames;
    // Condition 1b: More than "MinFrames" have passed and Local Mapping is idle
    const bool c1b = ((mCurrentFrame.mnId>=mnLastKeyFrameId+mMinFrames) && bLocalMappingIdle);
    //Condition 1c: tracking is weak
    const bool c1c = mSensor!=System::MONOCULAR && mSensor!=System::IMU_MONOCULAR && mSensor!=System::IMU_STEREO && (mnMatchesInliers<nRefMatches*0.25 || bNeedToInsertClose) ;
    // Condition 2: Few tracked points compared to reference keyframe. Lots of visual odometry compared to map matches.
    const bool c2 = (((mnMatchesInliers<nRefMatches*thRefRatio || bNeedToInsertClose)) && mnMatchesInliers>15);

    // Temporal condition for Inertial cases
    bool c3 = false;
    if(mpLastKeyFrame)
    {
        if (mSensor==System::IMU_MONOCULAR)
        {
            if ((mCurrentFrame.mTimeStamp-mpLastKeyFrame->mTimeStamp)>=0.5)
                c3 = true;
        }
        else if (mSensor==System::IMU_STEREO)
        {
            if ((mCurrentFrame.mTimeStamp-mpLastKeyFrame->mTimeStamp)>=0.5)
                c3 = true;
        }
    }

    bool c4 = false;
    if ((((mnMatchesInliers<75) && (mnMatchesInliers>15)) || mState==RECENTLY_LOST) && ((mSensor == System::IMU_MONOCULAR))) // MODIFICATION_2, originally ((((mnMatchesInliers<75) && (mnMatchesInliers>15)) || mState==RECENTLY_LOST) && ((mSensor == System::IMU_MONOCULAR)))
        c4=true;
    else
        c4=false;

    if(((c1a||c1b||c1c) && c2)||c3 ||c4)
    {
        // If the mapping accepts keyframes, insert keyframe.
        // Otherwise send a signal to interrupt BA
        if(bLocalMappingIdle)
        {
            return true;
        }
        else
        {
            mpLocalMapper->InterruptBA();
            if(mSensor!=System::MONOCULAR  && mSensor!=System::IMU_MONOCULAR)
            {
                if(mpLocalMapper->KeyframesInQueue()<3)
                    return true;
                else
                    return false;
            }
            else
                return false;
        }
    }
    else
        return false;
}

void Tracking::CreateNewKeyFrame()
{
    if(mpLocalMapper->IsInitializing())
        return;

    if(!mpLocalMapper->SetNotStop(true))
        return;

    // NOTE: mvDepth was already filled by PrepareLidarConstraints() for this very
    // frame/sweep (the projection only needs Tcb, so the pose does not matter).
    int n_filled = 0;
    for(int i = 0; i < mCurrentFrame.N; ++i)
        if((int)mCurrentFrame.mvDepth.size() > i && mCurrentFrame.mvDepth[i] > 0.f) ++n_filled;

    // [F2c KF-NaN-GUARD] A keyframe created from a non-finite pose poisons the whole
    // map: GetImuPosition() then returns NaN and every later diagnostic prints
    // "|d_anchor|=-nan" (the run before this guard died with exit -11 that way).
    // Name the culprit frame and do not insert it.
    {
        const cv::Mat &TcwChk = mCurrentFrame.mTcw;
        if(TcwChk.empty() || TcwChk.rows != 4 || TcwChk.cols != 4 || !cv::checkRange(TcwChk))
        {
            cout << "[F2c KF-NaN-GUARD] frame " << mCurrentFrame.mnId
                 << ": non-finite pose at keyframe creation -> NOT inserting this keyframe"
                 << " (state=" << mState << ")" << endl;
            return;
        }
    }

    KeyFrame* pKF = new KeyFrame(mCurrentFrame,mpAtlas->GetCurrentMap(),mpKeyFrameDB);

    // [F11 TD-EST] monitor the residual camera-IMU time offset on every new
    // keyframe pair (mpLastKeyFrame is still the PREVIOUS keyframe here).
    EstimateTimeOffsetOnline(mpLastKeyFrame, pKF);

    // Hand the feature-level LiDAR observations to the keyframe so the back-end
    // can use them as shared landmarks (see KeyFrame::mvLidarLandmarks).
    {
        for (const LidarConstraint &c : mCurrentFrame.mvLidarConstraints)
            if (c.src == 0) pKF->mvLidarLandmarks.push_back(c);
    }

    if(mpAtlas->isImuInitialized())
        pKF->bImu = true;

    pKF->SetNewBias(mCurrentFrame.mImuBias);
    mpReferenceKF = pKF;
    mCurrentFrame.mpReferenceKF = pKF;

    if(mpLastKeyFrame)
    {
        pKF->mPrevKF = mpLastKeyFrame;
        mpLastKeyFrame->mNextKF = pKF;
    }
    else
        Verbose::PrintMess("No last KF in KF creation!!", Verbose::VERBOSITY_NORMAL);

    // Reset preintegration from last KF (Create new object)
    if (mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO)
    {
        mpImuPreintegratedFromLastKF = new IMU::Preintegrated(pKF->GetImuBias(),pKF->mImuCalib);
    }

    // ------------------------------------------------------------------
    //  V-d map points: features whose depth is measured by the LiDAR sweep are
    //  turned into map points directly, no triangulation involved. This is the
    //  strongest visual constraint available in a monocular system, so they are
    //  created as early as possible.
    // ------------------------------------------------------------------
    static const bool visdepth_points_enabled = []() {
        const char *e = getenv("ORB3_VISDEPTH_POINTS");
        return (e == nullptr) ? 0 : std::atoi(e);  // opt-in until validated
    }();
    if(visdepth_points_enabled && mSensor == System::IMU_MONOCULAR &&
       mCurrentFrame.mvDepth.size() == (size_t)mCurrentFrame.N)
    {
        mCurrentFrame.UpdatePoseMatrices();
        int n_new = 0;
        const int max_points = 150;
        for(int i = 0; i < mCurrentFrame.N && n_new < max_points; ++i)
        {
            if(mCurrentFrame.mvpMapPoints[i]) continue;
            const float z = mCurrentFrame.mvDepth[i];
            if(!(z > 0.5f) || z > 30.f) continue;
            // world point straight from Tcw (do not rely on Frame::mRwc/mOw here)
            const cv::Point3f ray = mCurrentFrame.mpCamera->unproject(mCurrentFrame.mvKeysUn[i].pt);
            const Eigen::Vector3d Pc(ray.x * z, ray.y * z, z);
            const Eigen::Matrix3d Rcw = Converter::toMatrix3d(mCurrentFrame.mTcw.rowRange(0,3).colRange(0,3));
            const Eigen::Vector3d tcw = Converter::toVector3d(mCurrentFrame.mTcw.rowRange(0,3).col(3));
            const Eigen::Vector3d Pw = Rcw.transpose() * (Pc - tcw);
            cv::Mat x3D = (cv::Mat_<float>(3,1) << (float)Pw.x(), (float)Pw.y(), (float)Pw.z());
            MapPoint* pMP = new MapPoint(x3D, pKF, mpAtlas->GetCurrentMap());
            pKF->AddMapPoint(pMP, i);
            pMP->AddObservation(pKF, i);
            pMP->ComputeDistinctiveDescriptors();
            pMP->UpdateNormalAndDepth();
            mpAtlas->AddMapPoint(pMP);
            mCurrentFrame.mvpMapPoints[i] = pMP;
            mCurrentFrame.mvbOutlier[i] = false;
            ++n_new;
        }
        if(getenv("ORB3_VISDEPTH_VERBOSE"))
            std::cout << "VISDEPTH new map points: " << n_new
                      << " (filled " << n_filled << "/" << mCurrentFrame.N
                      << ", KF " << pKF->mnId << ")" << std::endl;
    }

    if(mSensor!=System::MONOCULAR && mSensor != System::IMU_MONOCULAR) // TODO check if incluide imu_stereo
    {
        mCurrentFrame.UpdatePoseMatrices();
        // cout << "create new MPs" << endl;
        // We sort points by the measured depth by the stereo/RGBD sensor.
        // We create all those MapPoints whose depth < mThDepth.
        // If there are less than 100 close points we create the 100 closest.
        int maxPoint = 100;
        if(mSensor == System::IMU_STEREO)
            maxPoint = 100;

        vector<pair<float,int> > vDepthIdx;
        int N = (mCurrentFrame.Nleft != -1) ? mCurrentFrame.Nleft : mCurrentFrame.N;
        vDepthIdx.reserve(mCurrentFrame.N);
        for(int i=0; i<N; i++)
        {
            float z = mCurrentFrame.mvDepth[i];
            if(z>0)
            {
                vDepthIdx.push_back(make_pair(z,i));
            }
        }

        if(!vDepthIdx.empty())
        {
            sort(vDepthIdx.begin(),vDepthIdx.end());

            int nPoints = 0;
            for(size_t j=0; j<vDepthIdx.size();j++)
            {
                int i = vDepthIdx[j].second;

                bool bCreateNew = false;

                MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];
                if(!pMP)
                    bCreateNew = true;
                else if(pMP->Observations()<1)
                {
                    bCreateNew = true;
                    mCurrentFrame.mvpMapPoints[i] = static_cast<MapPoint*>(NULL);
                }

                if(bCreateNew)
                {
                    cv::Mat x3D;

                    if(mCurrentFrame.Nleft == -1){
                        x3D = mCurrentFrame.UnprojectStereo(i);
                    }
                    else{
                        x3D = mCurrentFrame.UnprojectStereoFishEye(i);
                    }

                    MapPoint* pNewMP = new MapPoint(x3D,pKF,mpAtlas->GetCurrentMap());
                    pNewMP->AddObservation(pKF,i);

                    //Check if it is a stereo observation in order to not
                    //duplicate mappoints
                    if(mCurrentFrame.Nleft != -1 && mCurrentFrame.mvLeftToRightMatch[i] >= 0){
                        mCurrentFrame.mvpMapPoints[mCurrentFrame.Nleft + mCurrentFrame.mvLeftToRightMatch[i]]=pNewMP;
                        pNewMP->AddObservation(pKF,mCurrentFrame.Nleft + mCurrentFrame.mvLeftToRightMatch[i]);
                        pKF->AddMapPoint(pNewMP,mCurrentFrame.Nleft + mCurrentFrame.mvLeftToRightMatch[i]);
                    }

                    pKF->AddMapPoint(pNewMP,i);
                    pNewMP->ComputeDistinctiveDescriptors();
                    pNewMP->UpdateNormalAndDepth();
                    mpAtlas->AddMapPoint(pNewMP);

                    mCurrentFrame.mvpMapPoints[i]=pNewMP;
                    nPoints++;
                }
                else
                {
                    nPoints++; // TODO check ???
                }

                if(vDepthIdx[j].first>mThDepth && nPoints>maxPoint)
                {
                    break;
                }
            }

            Verbose::PrintMess("new mps for stereo KF: " + to_string(nPoints), Verbose::VERBOSITY_NORMAL);

        }
    }


    mpLocalMapper->InsertKeyFrame(pKF);

    mpLocalMapper->SetNotStop(false);

    mnLastKeyFrameId = mCurrentFrame.mnId;

    AdoptAnchor(pKF);
    //cout  << "end creating new KF" << endl;
}

void Tracking::SearchLocalPoints()
{
    // Do not search map points already matched
    for(vector<MapPoint*>::iterator vit=mCurrentFrame.mvpMapPoints.begin(), vend=mCurrentFrame.mvpMapPoints.end(); vit!=vend; vit++)
    {
        MapPoint* pMP = *vit;
        if(pMP)
        {
            if(pMP->isBad())
            {
                *vit = static_cast<MapPoint*>(NULL);
            }
            else
            {
                pMP->IncreaseVisible();
                pMP->mnLastFrameSeen = mCurrentFrame.mnId;
                pMP->mbTrackInView = false;
                pMP->mbTrackInViewR = false;
            }
        }
    }

    int nToMatch=0;

    // Project points in frame and check its visibility
    for(vector<MapPoint*>::iterator vit=mvpLocalMapPoints.begin(), vend=mvpLocalMapPoints.end(); vit!=vend; vit++)
    {
        MapPoint* pMP = *vit;

        if(pMP->mnLastFrameSeen == mCurrentFrame.mnId)
            continue;
        if(pMP->isBad())
            continue;
        // Project (this fills MapPoint variables for matching)
        if(mCurrentFrame.isInFrustum(pMP,0.5))
        {
            pMP->IncreaseVisible();
            nToMatch++;
        }
        if(pMP->mbTrackInView)
        {
            mCurrentFrame.mmProjectPoints[pMP->mnId] = cv::Point2f(pMP->mTrackProjX, pMP->mTrackProjY);
        }
    }

    if(nToMatch>0)
    {
        ORBmatcher matcher(0.8);
        int th = 1;
        if(mSensor==System::RGBD)
            th=3;
        if(mpAtlas->isImuInitialized())
        {
            if(mpAtlas->GetCurrentMap()->GetIniertialBA2())
                th=2;
            else
                th=3;
        }
        else if(!mpAtlas->isImuInitialized() && (mSensor==System::IMU_MONOCULAR || mSensor==System::IMU_STEREO))
        {
            th=10;
        }

        // If the camera has been relocalised recently, perform a coarser search
        if(mCurrentFrame.mnId<mnLastRelocFrameId+2)
            th=5;

        if(mState==LOST || mState==RECENTLY_LOST) // Lost for less than 1 second
            th=15; // 15

        int matches = matcher.SearchByProjection(mCurrentFrame, mvpLocalMapPoints, th, mpLocalMapper->mbFarPoints, mpLocalMapper->mThFarPoints);

        // [F9 WIDE-RETRY] Once the IMU is initialised this search runs with th=2 px
        // (th=3 before VIBA2, see above) and there is NO widened retry: `matches` is
        // computed and then thrown away. The visual path in TrackWithMotionModel does
        // have one (`nmatches<20 -> 2*th`), so the VIO configuration ends up strictly
        // tighter than the pure-vision one at exactly the point where the prior is
        // least trustworthy. Measured size of the problem: a 50 ms camera-IMU offset
        // at 0.2 rad/s projects to ~6.5 px with fx=646.78, i.e. 3x the 2 px window --
        // so a prior that is merely not perfect loses the matches instead of just
        // degrading them. Retry wide when the tight pass found too few.
        //
        // ORB3_WIDE_RETRY=1 enables it (default off, A/B knob).
        {
            static const bool mbWideRetry = []() {
                const char *e = getenv("ORB3_WIDE_RETRY");
                return (e != nullptr) && (std::atoi(e) != 0);
            }();
            static const int nWideMin = []() {
                const char *e = getenv("ORB3_WIDE_RETRY_MIN");
                return (e != nullptr) ? std::atoi(e) : 20;
            }();
            static const int nWideTh = []() {
                const char *e = getenv("ORB3_WIDE_RETRY_TH");
                return (e != nullptr) ? std::atoi(e) : 15;
            }();
            static long nWideUsed = 0;
            if(mbWideRetry && matches < nWideMin && th < nWideTh)
            {
                const int matches2 = matcher.SearchByProjection(mCurrentFrame, mvpLocalMapPoints,
                                                                nWideTh, mpLocalMapper->mbFarPoints,
                                                                mpLocalMapper->mThFarPoints);
                if(++nWideUsed % 50 == 1)
                    cout << "[F9 WIDE-RETRY] frame " << mCurrentFrame.mnId << ": th " << th
                         << " -> " << nWideTh << " px gave " << matches << " -> " << matches2
                         << " matches (" << nWideUsed << "x)" << endl;
                matches = matches2;
            }
        }
    }
}

void Tracking::UpdateLocalMap()
{
    // This is for visualization
    mpAtlas->SetReferenceMapPoints(mvpLocalMapPoints);

    // Update
    UpdateLocalKeyFrames();
    UpdateLocalPoints();
}

void Tracking::UpdateLocalPoints()
{
    mvpLocalMapPoints.clear();

    int count_pts = 0;

    for(vector<KeyFrame*>::const_reverse_iterator itKF=mvpLocalKeyFrames.rbegin(), itEndKF=mvpLocalKeyFrames.rend(); itKF!=itEndKF; ++itKF)
    {
        KeyFrame* pKF = *itKF;
        const vector<MapPoint*> vpMPs = pKF->GetMapPointMatches();

        for(vector<MapPoint*>::const_iterator itMP=vpMPs.begin(), itEndMP=vpMPs.end(); itMP!=itEndMP; itMP++)
        {

            MapPoint* pMP = *itMP;
            if(!pMP)
                continue;
            if(pMP->mnTrackReferenceForFrame==mCurrentFrame.mnId)
                continue;
            if(!pMP->isBad())
            {
                count_pts++;
                mvpLocalMapPoints.push_back(pMP);
                pMP->mnTrackReferenceForFrame=mCurrentFrame.mnId;
            }
        }
    }
}


void Tracking::UpdateLocalKeyFrames()
{
    // Each map point vote for the keyframes in which it has been observed
    map<KeyFrame*,int> keyframeCounter;
    if(!mpAtlas->isImuInitialized() || (mCurrentFrame.mnId<mnLastRelocFrameId+2))
    {
        for(int i=0; i<mCurrentFrame.N; i++)
        {
            MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];
            if(pMP)
            {
                if(!pMP->isBad())
                {
                    const map<KeyFrame*,tuple<int,int>> observations = pMP->GetObservations();
                    for(map<KeyFrame*,tuple<int,int>>::const_iterator it=observations.begin(), itend=observations.end(); it!=itend; it++)
                        keyframeCounter[it->first]++;
                }
                else
                {
                    mCurrentFrame.mvpMapPoints[i]=NULL;
                }
            }
        }
    }
    else
    {
        for(int i=0; i<mLastFrame.N; i++)
        {
            // Using lastframe since current frame has not matches yet
            if(mLastFrame.mvpMapPoints[i])
            {
                MapPoint* pMP = mLastFrame.mvpMapPoints[i];
                if(!pMP)
                    continue;
                if(!pMP->isBad())
                {
                    const map<KeyFrame*,tuple<int,int>> observations = pMP->GetObservations();
                    for(map<KeyFrame*,tuple<int,int>>::const_iterator it=observations.begin(), itend=observations.end(); it!=itend; it++)
                        keyframeCounter[it->first]++;
                }
                else
                {
                    // MODIFICATION
                    mLastFrame.mvpMapPoints[i]=NULL;
                }
            }
        }
    }


    int max=0;
    KeyFrame* pKFmax= static_cast<KeyFrame*>(NULL);

    mvpLocalKeyFrames.clear();
    mvpLocalKeyFrames.reserve(3*keyframeCounter.size());

    // All keyframes that observe a map point are included in the local map. Also check which keyframe shares most points
    for(map<KeyFrame*,int>::const_iterator it=keyframeCounter.begin(), itEnd=keyframeCounter.end(); it!=itEnd; it++)
    {
        KeyFrame* pKF = it->first;

        if(pKF->isBad())
            continue;

        if(it->second>max)
        {
            max=it->second;
            pKFmax=pKF;
        }

        mvpLocalKeyFrames.push_back(pKF);
        pKF->mnTrackReferenceForFrame = mCurrentFrame.mnId;
    }

    // Include also some not-already-included keyframes that are neighbors to already-included keyframes
    for(vector<KeyFrame*>::const_iterator itKF=mvpLocalKeyFrames.begin(), itEndKF=mvpLocalKeyFrames.end(); itKF!=itEndKF; itKF++)
    {
        // Limit the number of keyframes
        if(mvpLocalKeyFrames.size()>80) // 80
            break;

        KeyFrame* pKF = *itKF;

        const vector<KeyFrame*> vNeighs = pKF->GetBestCovisibilityKeyFrames(10);


        for(vector<KeyFrame*>::const_iterator itNeighKF=vNeighs.begin(), itEndNeighKF=vNeighs.end(); itNeighKF!=itEndNeighKF; itNeighKF++)
        {
            KeyFrame* pNeighKF = *itNeighKF;
            if(!pNeighKF->isBad())
            {
                if(pNeighKF->mnTrackReferenceForFrame!=mCurrentFrame.mnId)
                {
                    mvpLocalKeyFrames.push_back(pNeighKF);
                    pNeighKF->mnTrackReferenceForFrame=mCurrentFrame.mnId;
                    break;
                }
            }
        }

        const set<KeyFrame*> spChilds = pKF->GetChilds();
        for(set<KeyFrame*>::const_iterator sit=spChilds.begin(), send=spChilds.end(); sit!=send; sit++)
        {
            KeyFrame* pChildKF = *sit;
            if(!pChildKF->isBad())
            {
                if(pChildKF->mnTrackReferenceForFrame!=mCurrentFrame.mnId)
                {
                    mvpLocalKeyFrames.push_back(pChildKF);
                    pChildKF->mnTrackReferenceForFrame=mCurrentFrame.mnId;
                    break;
                }
            }
        }

        KeyFrame* pParent = pKF->GetParent();
        if(pParent)
        {
            if(pParent->mnTrackReferenceForFrame!=mCurrentFrame.mnId)
            {
                mvpLocalKeyFrames.push_back(pParent);
                pParent->mnTrackReferenceForFrame=mCurrentFrame.mnId;
                break;
            }
        }
    }

    // Add 10 last temporal KFs (mainly for IMU)
    if((mSensor == System::IMU_MONOCULAR || mSensor == System::IMU_STEREO) &&mvpLocalKeyFrames.size()<80)
    {
        //cout << "CurrentKF: " << mCurrentFrame.mnId << endl;
        KeyFrame* tempKeyFrame = mCurrentFrame.mpLastKeyFrame;

        const int Nd = 20;
        for(int i=0; i<Nd; i++){
            if (!tempKeyFrame)
                break;
            //cout << "tempKF: " << tempKeyFrame << endl;
            if(tempKeyFrame->mnTrackReferenceForFrame!=mCurrentFrame.mnId)
            {
                mvpLocalKeyFrames.push_back(tempKeyFrame);
                tempKeyFrame->mnTrackReferenceForFrame=mCurrentFrame.mnId;
                tempKeyFrame=tempKeyFrame->mPrevKF;
            }
        }
    }

    if(pKFmax)
    {
        mpReferenceKF = pKFmax;
        mCurrentFrame.mpReferenceKF = mpReferenceKF;
    }
}

bool Tracking::Relocalization()
{
    Verbose::PrintMess("Starting relocalization", Verbose::VERBOSITY_NORMAL);
    // Compute Bag of Words Vector
    mCurrentFrame.ComputeBoW();

    // Relocalization is performed when tracking is lost
    // Track Lost: Query KeyFrame Database for keyframe candidates for relocalisation
    vector<KeyFrame*> vpCandidateKFs = mpKeyFrameDB->DetectRelocalizationCandidates(&mCurrentFrame, mpAtlas->GetCurrentMap());

    if(vpCandidateKFs.empty()) {
        Verbose::PrintMess("There are not candidates", Verbose::VERBOSITY_NORMAL);
        return false;
    }

    const int nKFs = vpCandidateKFs.size();

    // We perform first an ORB matching with each candidate
    // If enough matches are found we setup a PnP solver
    ORBmatcher matcher(0.75,true);

    vector<MLPnPsolver*> vpMLPnPsolvers;
    vpMLPnPsolvers.resize(nKFs);

    vector<vector<MapPoint*> > vvpMapPointMatches;
    vvpMapPointMatches.resize(nKFs);

    vector<bool> vbDiscarded;
    vbDiscarded.resize(nKFs);

    int nCandidates=0;

    for(int i=0; i<nKFs; i++)
    {
        KeyFrame* pKF = vpCandidateKFs[i];
        if(pKF->isBad())
            vbDiscarded[i] = true;
        else
        {
            int nmatches = matcher.SearchByBoW(pKF,mCurrentFrame,vvpMapPointMatches[i]);
            if(nmatches<15)
            {
                vbDiscarded[i] = true;
                continue;
            }
            else
            {
                MLPnPsolver* pSolver = new MLPnPsolver(mCurrentFrame,vvpMapPointMatches[i]);
                pSolver->SetRansacParameters(0.99,10,300,6,0.5,5.991);  //This solver needs at least 6 points
                vpMLPnPsolvers[i] = pSolver;
            }
        }
    }

    // Alternatively perform some iterations of P4P RANSAC
    // Until we found a camera pose supported by enough inliers
    bool bMatch = false;
    ORBmatcher matcher2(0.9,true);

    while(nCandidates>0 && !bMatch)
    {
        for(int i=0; i<nKFs; i++)
        {
            if(vbDiscarded[i])
                continue;

            // Perform 5 Ransac Iterations
            vector<bool> vbInliers;
            int nInliers;
            bool bNoMore;

            MLPnPsolver* pSolver = vpMLPnPsolvers[i];
            cv::Mat Tcw = pSolver->iterate(5,bNoMore,vbInliers,nInliers);

            // If Ransac reachs max. iterations discard keyframe
            if(bNoMore)
            {
                vbDiscarded[i]=true;
                nCandidates--;
            }

            // If a Camera Pose is computed, optimize
            if(!Tcw.empty())
            {
                Tcw.copyTo(mCurrentFrame.mTcw);

                set<MapPoint*> sFound;

                const int np = vbInliers.size();

                for(int j=0; j<np; j++)
                {
                    if(vbInliers[j])
                    {
                        mCurrentFrame.mvpMapPoints[j]=vvpMapPointMatches[i][j];
                        sFound.insert(vvpMapPointMatches[i][j]);
                    }
                    else
                        mCurrentFrame.mvpMapPoints[j]=NULL;
                }

                int nGood = Optimizer::PoseOptimization(&mCurrentFrame);

                if(nGood<10)
                    continue;

                for(int io =0; io<mCurrentFrame.N; io++)
                    if(mCurrentFrame.mvbOutlier[io])
                        mCurrentFrame.mvpMapPoints[io]=static_cast<MapPoint*>(NULL);

                // If few inliers, search by projection in a coarse window and optimize again
                if(nGood<50)
                {
                    int nadditional =matcher2.SearchByProjection(mCurrentFrame,vpCandidateKFs[i],sFound,10,100);

                    if(nadditional+nGood>=50)
                    {
                        nGood = Optimizer::PoseOptimization(&mCurrentFrame);

                        // If many inliers but still not enough, search by projection again in a narrower window
                        // the camera has been already optimized with many points
                        if(nGood>30 && nGood<50)
                        {
                            sFound.clear();
                            for(int ip =0; ip<mCurrentFrame.N; ip++)
                                if(mCurrentFrame.mvpMapPoints[ip])
                                    sFound.insert(mCurrentFrame.mvpMapPoints[ip]);
                            nadditional =matcher2.SearchByProjection(mCurrentFrame,vpCandidateKFs[i],sFound,3,64);

                            // Final optimization
                            if(nGood+nadditional>=50)
                            {
                                nGood = Optimizer::PoseOptimization(&mCurrentFrame);

                                for(int io =0; io<mCurrentFrame.N; io++)
                                    if(mCurrentFrame.mvbOutlier[io])
                                        mCurrentFrame.mvpMapPoints[io]=NULL;
                            }
                        }
                    }
                }


                // If the pose is supported by enough inliers stop ransacs and continue
                if(nGood>=50)
                {
                    bMatch = true;
                    break;
                }
            }
        }
    }

    if(!bMatch)
    {
        return false;
    }
    else
    {
        mnLastRelocFrameId = mCurrentFrame.mnId;
        cout << "Relocalized!!" << endl;
        return true;
    }

}

void Tracking::Reset(bool bLocMap)
{
    Verbose::PrintMess("System Reseting", Verbose::VERBOSITY_NORMAL);

    if(mpViewer)
    {
        mpViewer->RequestStop();
        while(!mpViewer->isStopped())
            usleep(3000);
    }

    // Reset Local Mapping
    if (!bLocMap)
    {
        Verbose::PrintMess("Reseting Local Mapper...", Verbose::VERBOSITY_NORMAL);
        mpLocalMapper->RequestReset();
        Verbose::PrintMess("done", Verbose::VERBOSITY_NORMAL);
    }


    // Reset Loop Closing
    Verbose::PrintMess("Reseting Loop Closing...", Verbose::VERBOSITY_NORMAL);
    mpLoopClosing->RequestReset();
    Verbose::PrintMess("done", Verbose::VERBOSITY_NORMAL);

    // Clear BoW Database
    Verbose::PrintMess("Reseting Database...", Verbose::VERBOSITY_NORMAL);
    mpKeyFrameDB->clear();
    Verbose::PrintMess("done", Verbose::VERBOSITY_NORMAL);

    // Clear Map (this erase MapPoints and KeyFrames)
    mpAtlas->clearAtlas();
    mpAtlas->CreateNewMap();
    if (mSensor==System::IMU_STEREO || mSensor == System::IMU_MONOCULAR)
        mpAtlas->SetInertialSensor();
    mnInitialFrameId = 0;

    KeyFrame::nNextId = 0;
    Frame::nNextId = 0;
    mState = NO_IMAGES_YET;

    if(mpInitializer)
    {
        delete mpInitializer;
        mpInitializer = static_cast<Initializer*>(NULL);
    }
    mbSetInit=false;

    mlRelativeFramePoses.clear();
    mlpReferences.clear();
    mlFrameTimes.clear();
    mlbLost.clear();
    mCurrentFrame = Frame();
    mnLastRelocFrameId = 0;
    mLastFrame = Frame();
    mpReferenceKF = static_cast<KeyFrame*>(NULL);
    ReleaseAnchor();
    mvIniMatches.clear();

    if(mpViewer)
        mpViewer->Release();

    Verbose::PrintMess("   End reseting! ", Verbose::VERBOSITY_NORMAL);
}

void Tracking::ResetActiveMap(bool bLocMap)
{
    Verbose::PrintMess("Active map Reseting", Verbose::VERBOSITY_NORMAL);
    if(mpViewer)
    {
        mpViewer->RequestStop();
        while(!mpViewer->isStopped())
            usleep(3000);
    }

    Map* pMap = mpAtlas->GetCurrentMap();

    if (!bLocMap)
    {
        Verbose::PrintMess("Reseting Local Mapper...", Verbose::VERBOSITY_NORMAL);
        mpLocalMapper->RequestResetActiveMap(pMap);
        Verbose::PrintMess("done", Verbose::VERBOSITY_NORMAL);
    }

    // Reset Loop Closing
    Verbose::PrintMess("Reseting Loop Closing...", Verbose::VERBOSITY_NORMAL);
    mpLoopClosing->RequestResetActiveMap(pMap);
    Verbose::PrintMess("done", Verbose::VERBOSITY_NORMAL);

    // Clear BoW Database
    Verbose::PrintMess("Reseting Database", Verbose::VERBOSITY_NORMAL);
    mpKeyFrameDB->clearMap(pMap); // Only clear the active map references
    Verbose::PrintMess("done", Verbose::VERBOSITY_NORMAL);

    // Clear Map (this erase MapPoints and KeyFrames)
    mpAtlas->clearMap();


    //KeyFrame::nNextId = mpAtlas->GetLastInitKFid();
    //Frame::nNextId = mnLastInitFrameId;
    mnLastInitFrameId = Frame::nNextId;
    mnLastRelocFrameId = mnLastInitFrameId;
    mState = NO_IMAGES_YET; //NOT_INITIALIZED;

    if(mpInitializer)
    {
        delete mpInitializer;
        mpInitializer = static_cast<Initializer*>(NULL);
    }

    list<bool> lbLost;
    // lbLost.reserve(mlbLost.size());
    unsigned int index = mnFirstFrameId;
    cout << "mnFirstFrameId = " << mnFirstFrameId << endl;
    for(Map* pMap : mpAtlas->GetAllMaps())
    {
        if(pMap->GetAllKeyFrames().size() > 0)
        {
            if(index > pMap->GetLowerKFID())
                index = pMap->GetLowerKFID();
        }
    }

    //cout << "First Frame id: " << index << endl;
    int num_lost = 0;
    cout << "mnInitialFrameId = " << mnInitialFrameId << endl;

    for(list<bool>::iterator ilbL = mlbLost.begin(); ilbL != mlbLost.end(); ilbL++)
    {
        if(index < mnInitialFrameId)
            lbLost.push_back(*ilbL);
        else
        {
            lbLost.push_back(true);
            num_lost += 1;
        }

        index++;
    }
    cout << num_lost << " Frames had been set to lost" << endl;

    mlbLost = lbLost;

    mnInitialFrameId = mCurrentFrame.mnId;
    mnLastRelocFrameId = mCurrentFrame.mnId;

    mCurrentFrame = Frame();
    mLastFrame = Frame();
    mpReferenceKF = static_cast<KeyFrame*>(NULL);
    ReleaseAnchor();
    mvIniMatches.clear();

    // ---- the LiDAR map must go with the visual map -------------------------
    // mpLidarMap is expressed in the WORLD FRAME of the map being thrown away.
    // The original reset path cleared the visual map and left it alive, so after
    // a reset every registration matched a sweep in the new frame against points
    // left over from a different one. That is exactly the signature measured in
    // every jump frame: lidar_reg=0 (registration fails) at the same moment the
    // pose jumps; and the large keyframe-handover gaps (110/135 m) only ever
    // appeared in runs that contained map resets.
    if (mpLidarMap) mpLidarMap->clear();
    mfHavePrevLidarPose = false;
    mnLidarFailStreak = 0;
    mnLidarInsertOk = mnLidarInsertSkip = 0;
    mPrevImuPosCached.release();
    mPrevtcwb.release();
    mPrevCamCenter.release();
    mPrevFrameId = -1;
    mnLidarRescues = mnLidarRescuesTried = 0;
    // The LiDAR-only pose belongs to the map that was just thrown away; keeping it
    // would seed the new world frame with a pose from the old one.
    mLidarTwb.release();
    mbLidarTwbValid = false;
    std::cout << "[ RESET ] LiDAR map cleared with the visual map" << std::endl;

    if(mpViewer)
        mpViewer->Release();

    Verbose::PrintMess("   End reseting! ", Verbose::VERBOSITY_NORMAL);
}

vector<MapPoint*> Tracking::GetLocalMapMPS()
{
    return mvpLocalMapPoints;
}

void Tracking::ChangeCalibration(const string &strSettingPath)
{
    cv::FileStorage fSettings(strSettingPath, cv::FileStorage::READ);
    float fx = fSettings["Camera.fx"];
    float fy = fSettings["Camera.fy"];
    float cx = fSettings["Camera.cx"];
    float cy = fSettings["Camera.cy"];

    cv::Mat K = cv::Mat::eye(3,3,CV_32F);
    K.at<float>(0,0) = fx;
    K.at<float>(1,1) = fy;
    K.at<float>(0,2) = cx;
    K.at<float>(1,2) = cy;
    K.copyTo(mK);

    cv::Mat DistCoef(4,1,CV_32F);
    DistCoef.at<float>(0) = fSettings["Camera.k1"];
    DistCoef.at<float>(1) = fSettings["Camera.k2"];
    DistCoef.at<float>(2) = fSettings["Camera.p1"];
    DistCoef.at<float>(3) = fSettings["Camera.p2"];
    const float k3 = fSettings["Camera.k3"];
    if(k3!=0)
    {
        DistCoef.resize(5);
        DistCoef.at<float>(4) = k3;
    }
    DistCoef.copyTo(mDistCoef);

    mbf = fSettings["Camera.bf"];

    Frame::mbInitialComputations = true;
}

void Tracking::InformOnlyTracking(const bool &flag)
{
    mbOnlyTracking = flag;
}

void Tracking::UpdateFrameIMU(const float s, const IMU::Bias &b, KeyFrame* pCurrentKeyFrame)
{
    Map * pMap = pCurrentKeyFrame->GetMap();
    unsigned int index = mnFirstFrameId;
    list<ORB_SLAM3::KeyFrame*>::iterator lRit = mlpReferences.begin();
    list<bool>::iterator lbL = mlbLost.begin();
    for(list<cv::Mat>::iterator lit=mlRelativeFramePoses.begin(),lend=mlRelativeFramePoses.end();lit!=lend;lit++, lRit++, lbL++)
    {
        if(*lbL)
            continue;

        KeyFrame* pKF = *lRit;

        while(pKF->isBad())
        {
            pKF = pKF->GetParent();
        }

        if(pKF->GetMap() == pMap)
        {
            (*lit).rowRange(0,3).col(3)=(*lit).rowRange(0,3).col(3)*s;
        }
    }

    mLastBias = b;

    AdoptAnchor(pCurrentKeyFrame);

    mLastFrame.SetNewBias(mLastBias);
    mCurrentFrame.SetNewBias(mLastBias);

    cv::Mat Gz = (cv::Mat_<float>(3,1) << 0, 0, -IMU::GRAVITY_VALUE);

    cv::Mat twb1;
    cv::Mat Rwb1;
    cv::Mat Vwb1;
    float t12;

    while(!mCurrentFrame.imuIsPreintegrated())
    {
        usleep(500);
    }


    if(mLastFrame.mnId == mLastFrame.mpLastKeyFrame->mnFrameId)
    {
        mLastFrame.SetImuPoseVelocity(mLastFrame.mpLastKeyFrame->GetImuRotation(),
                                      mLastFrame.mpLastKeyFrame->GetImuPosition(),
                                      mLastFrame.mpLastKeyFrame->GetVelocity());
    }
    else
    {
        twb1 = mLastFrame.mpLastKeyFrame->GetImuPosition();
        Rwb1 = mLastFrame.mpLastKeyFrame->GetImuRotation();
        Vwb1 = mLastFrame.mpLastKeyFrame->GetVelocity();
        t12 = mLastFrame.mpImuPreintegrated->dT;

        mLastFrame.SetImuPoseVelocity(Rwb1*mLastFrame.mpImuPreintegrated->GetUpdatedDeltaRotation(),
                                      twb1 + Vwb1*t12 + 0.5f*t12*t12*Gz+ Rwb1*mLastFrame.mpImuPreintegrated->GetUpdatedDeltaPosition(),
                                      Vwb1 + Gz*t12 + Rwb1*mLastFrame.mpImuPreintegrated->GetUpdatedDeltaVelocity());
    }

    if (mCurrentFrame.mpImuPreintegrated)
    {
        twb1 = mCurrentFrame.mpLastKeyFrame->GetImuPosition();
        Rwb1 = mCurrentFrame.mpLastKeyFrame->GetImuRotation();
        Vwb1 = mCurrentFrame.mpLastKeyFrame->GetVelocity();
        t12 = mCurrentFrame.mpImuPreintegrated->dT;

        mCurrentFrame.SetImuPoseVelocity(Rwb1*mCurrentFrame.mpImuPreintegrated->GetUpdatedDeltaRotation(),
                                      twb1 + Vwb1*t12 + 0.5f*t12*t12*Gz+ Rwb1*mCurrentFrame.mpImuPreintegrated->GetUpdatedDeltaPosition(),
                                      Vwb1 + Gz*t12 + Rwb1*mCurrentFrame.mpImuPreintegrated->GetUpdatedDeltaVelocity());
    }

    mnFirstImuFrameId = mCurrentFrame.mnId;
}


cv::Mat Tracking::ComputeF12(KeyFrame *&pKF1, KeyFrame *&pKF2)
{
    cv::Mat R1w = pKF1->GetRotation();
    cv::Mat t1w = pKF1->GetTranslation();
    cv::Mat R2w = pKF2->GetRotation();
    cv::Mat t2w = pKF2->GetTranslation();

    cv::Mat R12 = R1w*R2w.t();
    cv::Mat t12 = -R1w*R2w.t()*t2w+t1w;

    cv::Mat t12x = Converter::tocvSkewMatrix(t12);

    const cv::Mat &K1 = pKF1->mK;
    const cv::Mat &K2 = pKF2->mK;


    return K1.t().inv()*t12x*R12*K2.inv();
}


void Tracking::CreateNewMapPoints()
{
    // Retrieve neighbor keyframes in covisibility graph
    const vector<KeyFrame*> vpKFs = mpAtlas->GetAllKeyFrames();

    ORBmatcher matcher(0.6,false);

    cv::Mat Rcw1 = mpLastKeyFrame->GetRotation();
    cv::Mat Rwc1 = Rcw1.t();
    cv::Mat tcw1 = mpLastKeyFrame->GetTranslation();
    cv::Mat Tcw1(3,4,CV_32F);
    Rcw1.copyTo(Tcw1.colRange(0,3));
    tcw1.copyTo(Tcw1.col(3));
    cv::Mat Ow1 = mpLastKeyFrame->GetCameraCenter();

    const float &fx1 = mpLastKeyFrame->fx;
    const float &fy1 = mpLastKeyFrame->fy;
    const float &cx1 = mpLastKeyFrame->cx;
    const float &cy1 = mpLastKeyFrame->cy;
    const float &invfx1 = mpLastKeyFrame->invfx;
    const float &invfy1 = mpLastKeyFrame->invfy;

    const float ratioFactor = 1.5f*mpLastKeyFrame->mfScaleFactor;

    int nnew=0;

    // Search matches with epipolar restriction and triangulate
    for(size_t i=0; i<vpKFs.size(); i++)
    {
        KeyFrame* pKF2 = vpKFs[i];
        if(pKF2==mpLastKeyFrame)
            continue;

        // Check first that baseline is not too short
        cv::Mat Ow2 = pKF2->GetCameraCenter();
        cv::Mat vBaseline = Ow2-Ow1;
        const float baseline = cv::norm(vBaseline);

        if((mSensor!=System::MONOCULAR)||(mSensor!=System::IMU_MONOCULAR))
        {
            if(baseline<pKF2->mb)
            continue;
        }
        else
        {
            const float medianDepthKF2 = pKF2->ComputeSceneMedianDepth(2);
            const float ratioBaselineDepth = baseline/medianDepthKF2;

            if(ratioBaselineDepth<0.01)
                continue;
        }

        // Compute Fundamental Matrix
        cv::Mat F12 = ComputeF12(mpLastKeyFrame,pKF2);

        // Search matches that fullfil epipolar constraint
        vector<pair<size_t,size_t> > vMatchedIndices;
        matcher.SearchForTriangulation(mpLastKeyFrame,pKF2,F12,vMatchedIndices,false);

        cv::Mat Rcw2 = pKF2->GetRotation();
        cv::Mat Rwc2 = Rcw2.t();
        cv::Mat tcw2 = pKF2->GetTranslation();
        cv::Mat Tcw2(3,4,CV_32F);
        Rcw2.copyTo(Tcw2.colRange(0,3));
        tcw2.copyTo(Tcw2.col(3));

        const float &fx2 = pKF2->fx;
        const float &fy2 = pKF2->fy;
        const float &cx2 = pKF2->cx;
        const float &cy2 = pKF2->cy;
        const float &invfx2 = pKF2->invfx;
        const float &invfy2 = pKF2->invfy;

        // Triangulate each match
        const int nmatches = vMatchedIndices.size();
        for(int ikp=0; ikp<nmatches; ikp++)
        {
            const int &idx1 = vMatchedIndices[ikp].first;
            const int &idx2 = vMatchedIndices[ikp].second;

            const cv::KeyPoint &kp1 = mpLastKeyFrame->mvKeysUn[idx1];
            const float kp1_ur=mpLastKeyFrame->mvuRight[idx1];
            bool bStereo1 = kp1_ur>=0;

            const cv::KeyPoint &kp2 = pKF2->mvKeysUn[idx2];
            const float kp2_ur = pKF2->mvuRight[idx2];
            bool bStereo2 = kp2_ur>=0;

            // Check parallax between rays
            cv::Mat xn1 = (cv::Mat_<float>(3,1) << (kp1.pt.x-cx1)*invfx1, (kp1.pt.y-cy1)*invfy1, 1.0);
            cv::Mat xn2 = (cv::Mat_<float>(3,1) << (kp2.pt.x-cx2)*invfx2, (kp2.pt.y-cy2)*invfy2, 1.0);

            cv::Mat ray1 = Rwc1*xn1;
            cv::Mat ray2 = Rwc2*xn2;
            const float cosParallaxRays = ray1.dot(ray2)/(cv::norm(ray1)*cv::norm(ray2));

            float cosParallaxStereo = cosParallaxRays+1;
            float cosParallaxStereo1 = cosParallaxStereo;
            float cosParallaxStereo2 = cosParallaxStereo;

            if(bStereo1)
                cosParallaxStereo1 = cos(2*atan2(mpLastKeyFrame->mb/2,mpLastKeyFrame->mvDepth[idx1]));
            else if(bStereo2)
                cosParallaxStereo2 = cos(2*atan2(pKF2->mb/2,pKF2->mvDepth[idx2]));

            cosParallaxStereo = min(cosParallaxStereo1,cosParallaxStereo2);

            cv::Mat x3D;
            if(cosParallaxRays<cosParallaxStereo && cosParallaxRays>0 && (bStereo1 || bStereo2 || cosParallaxRays<0.9998))
            {
                // Linear Triangulation Method
                cv::Mat A(4,4,CV_32F);
                A.row(0) = xn1.at<float>(0)*Tcw1.row(2)-Tcw1.row(0);
                A.row(1) = xn1.at<float>(1)*Tcw1.row(2)-Tcw1.row(1);
                A.row(2) = xn2.at<float>(0)*Tcw2.row(2)-Tcw2.row(0);
                A.row(3) = xn2.at<float>(1)*Tcw2.row(2)-Tcw2.row(1);

                cv::Mat w,u,vt;
                cv::SVD::compute(A,w,u,vt,cv::SVD::MODIFY_A| cv::SVD::FULL_UV);

                x3D = vt.row(3).t();

                if(x3D.at<float>(3)==0)
                    continue;

                // Euclidean coordinates
                x3D = x3D.rowRange(0,3)/x3D.at<float>(3);

            }
            else if(bStereo1 && cosParallaxStereo1<cosParallaxStereo2)
            {
                x3D = mpLastKeyFrame->UnprojectStereo(idx1);
            }
            else if(bStereo2 && cosParallaxStereo2<cosParallaxStereo1)
            {
                x3D = pKF2->UnprojectStereo(idx2);
            }
            else
                continue; //No stereo and very low parallax

            cv::Mat x3Dt = x3D.t();

            //Check triangulation in front of cameras
            float z1 = Rcw1.row(2).dot(x3Dt)+tcw1.at<float>(2);
            if(z1<=0)
                continue;

            float z2 = Rcw2.row(2).dot(x3Dt)+tcw2.at<float>(2);
            if(z2<=0)
                continue;

            //Check reprojection error in first keyframe
            const float &sigmaSquare1 = mpLastKeyFrame->mvLevelSigma2[kp1.octave];
            const float x1 = Rcw1.row(0).dot(x3Dt)+tcw1.at<float>(0);
            const float y1 = Rcw1.row(1).dot(x3Dt)+tcw1.at<float>(1);
            const float invz1 = 1.0/z1;

            if(!bStereo1)
            {
                float u1 = fx1*x1*invz1+cx1;
                float v1 = fy1*y1*invz1+cy1;
                float errX1 = u1 - kp1.pt.x;
                float errY1 = v1 - kp1.pt.y;
                if((errX1*errX1+errY1*errY1)>5.991*sigmaSquare1)
                    continue;
            }
            else
            {
                float u1 = fx1*x1*invz1+cx1;
                float u1_r = u1 - mpLastKeyFrame->mbf*invz1;
                float v1 = fy1*y1*invz1+cy1;
                float errX1 = u1 - kp1.pt.x;
                float errY1 = v1 - kp1.pt.y;
                float errX1_r = u1_r - kp1_ur;
                if((errX1*errX1+errY1*errY1+errX1_r*errX1_r)>7.8*sigmaSquare1)
                    continue;
            }

            //Check reprojection error in second keyframe
            const float sigmaSquare2 = pKF2->mvLevelSigma2[kp2.octave];
            const float x2 = Rcw2.row(0).dot(x3Dt)+tcw2.at<float>(0);
            const float y2 = Rcw2.row(1).dot(x3Dt)+tcw2.at<float>(1);
            const float invz2 = 1.0/z2;
            if(!bStereo2)
            {
                float u2 = fx2*x2*invz2+cx2;
                float v2 = fy2*y2*invz2+cy2;
                float errX2 = u2 - kp2.pt.x;
                float errY2 = v2 - kp2.pt.y;
                if((errX2*errX2+errY2*errY2)>5.991*sigmaSquare2)
                    continue;
            }
            else
            {
                float u2 = fx2*x2*invz2+cx2;
                float u2_r = u2 - mpLastKeyFrame->mbf*invz2;
                float v2 = fy2*y2*invz2+cy2;
                float errX2 = u2 - kp2.pt.x;
                float errY2 = v2 - kp2.pt.y;
                float errX2_r = u2_r - kp2_ur;
                if((errX2*errX2+errY2*errY2+errX2_r*errX2_r)>7.8*sigmaSquare2)
                    continue;
            }

            //Check scale consistency
            cv::Mat normal1 = x3D-Ow1;
            float dist1 = cv::norm(normal1);

            cv::Mat normal2 = x3D-Ow2;
            float dist2 = cv::norm(normal2);

            if(dist1==0 || dist2==0)
                continue;

            const float ratioDist = dist2/dist1;
            const float ratioOctave = mpLastKeyFrame->mvScaleFactors[kp1.octave]/pKF2->mvScaleFactors[kp2.octave];

            if(ratioDist*ratioFactor<ratioOctave || ratioDist>ratioOctave*ratioFactor)
                continue;

            // Triangulation is succesfull
            MapPoint* pMP = new MapPoint(x3D,mpLastKeyFrame,mpAtlas->GetCurrentMap());

            pMP->AddObservation(mpLastKeyFrame,idx1);
            pMP->AddObservation(pKF2,idx2);

            mpLastKeyFrame->AddMapPoint(pMP,idx1);
            pKF2->AddMapPoint(pMP,idx2);

            pMP->ComputeDistinctiveDescriptors();

            pMP->UpdateNormalAndDepth();

            mpAtlas->AddMapPoint(pMP);
            nnew++;
        }
    }
    TrackReferenceKeyFrame();
}

void Tracking::NewDataset()
{
    mnNumDataset++;
}

int Tracking::GetNumberDataset()
{
    return mnNumDataset;
}

int Tracking::GetMatchesInliers()
{
    return mnMatchesInliers;
}

} //namespace ORB_SLAM
