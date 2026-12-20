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


#ifndef TRACKING_H
#define TRACKING_H

#include<opencv2/core/core.hpp>
#include<opencv2/features2d/features2d.hpp>
#include <opencv2/video/tracking.hpp>

#include"Viewer.h"
#include"FrameDrawer.h"
#include"Atlas.h"
#include"LocalMapping.h"
#include"LoopClosing.h"
#include"Frame.h"
#include "ORBVocabulary.h"
#include"KeyFrameDatabase.h"
#include"ORBextractor.h"
#include<deque>
#include "LidarFeature.h"
#include "LidarMap.h"
#include "Initializer.h"
#include "MapDrawer.h"
#include "System.h"
#include "ImuTypes.h"

#include "GeometricCamera.h"

#include <mutex>
#include <unordered_set>

namespace ORB_SLAM3
{

class Viewer;
class FrameDrawer;
class Atlas;
class LocalMapping;
class LoopClosing;
class System;

class Tracking
{  

public:
    Tracking(System* pSys, ORBVocabulary* pVoc, FrameDrawer* pFrameDrawer, MapDrawer* pMapDrawer, Atlas* pAtlas,
             KeyFrameDatabase* pKFDB, const string &strSettingPath, const int sensor, const string &_nameSeq=std::string());

    ~Tracking();

    // Preprocess the input and call Track(). Extract features and performs stereo matching.
    cv::Mat GrabImageStereo(const cv::Mat &imRectLeft,const cv::Mat &imRectRight, const double &timestamp, string filename);
    cv::Mat GrabImageRGBD(const cv::Mat &imRGB,const cv::Mat &imD, const double &timestamp, string filename);
    cv::Mat GrabImageMonocular(const cv::Mat &im, const double &timestamp, string filename);
    // cv::Mat GrabImageImuMonocular(const cv::Mat &im, const double &timestamp);

    void GrabImuData(const IMU::Point &imuMeasurement);

    void SetLocalMapper(LocalMapping* pLocalMapper);
    void SetLoopClosing(LoopClosing* pLoopClosing);
    void SetViewer(Viewer* pViewer);
    void SetStepByStep(bool bSet);

    // Load new settings
    // The focal lenght should be similar or scale prediction will fail when projecting points
    void ChangeCalibration(const string &strSettingPath);

    // Use this function if you have deactivated local mapping and you only want to localize the camera.
    void InformOnlyTracking(const bool &flag);

    void UpdateFrameIMU(const float s, const IMU::Bias &b, KeyFrame* pCurrentKeyFrame);
    KeyFrame* GetLastKeyFrame()
    {
        return mpLastKeyFrame;
    }

    void CreateMapInAtlas();
    std::mutex mMutexTracks;

    //--
    void NewDataset();
    int GetNumberDataset();
    int GetMatchesInliers();
public:

    // Tracking states
    enum eTrackingState{
        SYSTEM_NOT_READY=-1,
        NO_IMAGES_YET=0,
        NOT_INITIALIZED=1,
        OK=2,
        RECENTLY_LOST=3,
        LOST=4,
        OK_KLT=5
    };

    eTrackingState mState;
    eTrackingState mLastProcessedState;

    // Input sensor
    int mSensor;

    // Current Frame
    Frame mCurrentFrame;
    Frame mLastFrame;

    cv::Mat mImGray;

    // Initialization Variables (Monocular)
    std::vector<int> mvIniLastMatches;
    std::vector<int> mvIniMatches;
    std::vector<cv::Point2f> mvbPrevMatched;
    std::vector<cv::Point3f> mvIniP3D;
    Frame mInitialFrame;

    // Lists used to recover the full camera trajectory at the end of the execution.
    // Basically we store the reference keyframe for each frame and its relative transformation
    list<cv::Mat> mlRelativeFramePoses;
    list<KeyFrame*> mlpReferences;
    list<double> mlFrameTimes;
    list<bool> mlbLost;

    // frames with estimated pose
    int mTrackedFr;
    bool mbStep;

    // True if local mapping is deactivated and we are performing only localization
    bool mbOnlyTracking;

    void Reset(bool bLocMap = false);
    void ResetActiveMap(bool bLocMap = false);

    float mMeanTrack;
    bool mbInitWith3KFs;
    double t0; // time-stamp of first read frame
    double t0vis; // time-stamp of first inserted keyframe
    double t0IMU; // time-stamp of IMU initialization


    vector<MapPoint*> GetLocalMapMPS();


    //TEST--
    cv::Mat M1l, M2l;
    cv::Mat M1r, M2r;

    bool mbWriteStats;

    // --- LiDAR front-end (front-end only, independent of the visual map) ---
    // Called by System right before each TrackMonocular(): hands over the deskewed
    // sweep expressed in the IMU/body frame at the image exposure time.
    void SetLidarFrame(const std::vector<float> &xyz, const std::vector<int> &lines,
                       const std::vector<float> &depth_pts = std::vector<float>());

    // Static IMU pre-initialization from the node: gravity direction in the
    // initial body frame plus directly measured gyro/accel biases.
    void SetInitialImuState(const std::vector<double> &gravity_dir,
                            const std::vector<double> &bg,
                            const std::vector<double> &ba);
    IMU::Bias InitialBias();   // measured bias if available, else zeros
    bool mbHasImuPreinit = false;
    Eigen::Vector3d mvGdirInit = Eigen::Vector3d(0, 0, -1);
    Eigen::Vector3d mBgInit = Eigen::Vector3d::Zero();
    Eigen::Vector3d mBaInit = Eigen::Vector3d::Zero();

    // fixed-size Eigen members below (Matrix4d) need aligned heap allocation
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

protected:

    // Main tracking function. It is independent of the input sensor.
    void Track();

    // Map initialization for stereo and RGB-D
    void StereoInitialization();

    // Map initialization for monocular
    void MonocularInitialization();
    void CreateNewMapPoints();
    cv::Mat ComputeF12(KeyFrame *&pKF1, KeyFrame *&pKF2);
    void CreateInitialMapMonocular();

    void CheckReplacedInLastFrame();
    bool TrackReferenceKeyFrame();
    void UpdateLastFrame();
    bool TrackWithMotionModel();
    bool PredictStateIMU();

    bool Relocalization();

    void UpdateLocalMap();
    void UpdateLocalPoints();
    void UpdateLocalKeyFrames();

    bool TrackLocalMap();
    bool TrackLocalMap_old();
    void SearchLocalPoints();

    bool NeedNewKeyFrame();
    void CreateNewKeyFrame();

    // Perform preintegration from last frame
    void PreintegrateIMU();

    // Reset IMU biases and compute frame velocity
    void ResetFrameIMU();
    void ComputeGyroBias(const vector<Frame*> &vpFs, float &bwx,  float &bwy, float &bwz);
    void ComputeVelocitiesAccBias(const vector<Frame*> &vpFs, float &bax,  float &bay, float &baz);


    bool mbMapUpdated;

    // Imu preintegration from last frame
    IMU::Preintegrated *mpImuPreintegratedFromLastKF;

    // Queue of IMU measurements between frames
    std::list<IMU::Point> mlQueueImuData;

    // [F11 TD-EST] Raw IMU ring buffer + online camera-IMU time-offset estimator.
    // mlQueueImuData above is CONSUMED by PreintegrateIMU, so a separate buffer is
    // needed to be able to read the gyro at an arbitrary (shifted) time.
    void EstimateTimeOffsetOnline(KeyFrame *pKFPrev, KeyFrame *pKFCur);
    std::deque<IMU::Point> mTdImuBuf;

    // Vector of IMU measurements from previous to current frame (to be filled by PreintegrateIMU)
    std::vector<IMU::Point> mvImuFromLastFrame;
    std::mutex mMutexImuQueue;

    // Imu calibration parameters
    IMU::Calib *mpImuCalib;

    // Last Bias Estimation (at keyframe creation)
    IMU::Bias mLastBias;

    // In case of performing only localization, this flag is true when there are no matches to
    // points in the map. Still tracking will continue if there are enough matches with temporal points.
    // In that case we are doing visual odometry. The system will try to do relocalization to recover
    // "zero-drift" localization to the map.
    bool mbVO;

    //Other Thread Pointers
    LocalMapping* mpLocalMapper;
    LoopClosing* mpLoopClosing;

    //ORB
    ORBextractor* mpORBextractorLeft, *mpORBextractorRight;
    ORBextractor* mpIniORBextractor;

    //BoW
    ORBVocabulary* mpORBVocabulary;
    KeyFrameDatabase* mpKeyFrameDB;

    // Initalization (only for monocular)
    Initializer* mpInitializer;
    bool mbSetInit;

    //Local Map
    KeyFrame* mpReferenceKF;
    std::vector<KeyFrame*> mvpLocalKeyFrames;
    std::vector<MapPoint*> mvpLocalMapPoints;
    
    // System
    System* mpSystem;
    
    //Drawers
    Viewer* mpViewer;
    FrameDrawer* mpFrameDrawer;
    MapDrawer* mpMapDrawer;
    bool bStepByStep;

    //Atlas
    Atlas* mpAtlas;

    //Calibration matrix
    cv::Mat mK;
    cv::Mat mDistCoef;
    float mbf;

    //New KeyFrame rules (according to fps)
    int mMinFrames;
    int mMaxFrames;

    int mnFirstImuFrameId;
    int mnFramesToResetIMU;

    // Threshold close/far points
    // Points seen as close by the stereo/RGBD sensor are considered reliable
    // and inserted from just one frame. Far points requiere a match in two keyframes.
    float mThDepth;

    // For RGB-D inputs only. For some datasets (e.g. TUM) the depthmap values are scaled.
    float mDepthMapFactor;

    //Current matches in frame
    int mnMatchesInliers;

    //Last Frame, KeyFrame and Relocalisation Info
    KeyFrame* mpLastKeyFrame;

    // --- LiDAR front-end state (not used by the back-end) ---
    LidarMap *mpLidarMap = nullptr;               // voxel local map of recent sweeps
    std::vector<Eigen::Vector3f> mCurLidarPts;    // current deskewed sweep (body frame)
    std::vector<Eigen::Vector3d> mCurLidarPtsd;   // same sweep in double precision (ICP)
    // LVI-SAM style depth cloud: body-frame {x,y,z,range} of the closest point per
    // angular cell (1 deg). Used for the per-feature depth association.
    std::vector<float> mCurDepthPts;
    int FillLidarDepthLVI();
    int FillLidarDepthRaycast();
    void DiagnoseDepthQuality();   // tracking-independent depth check
    std::vector<int> mCurLidarLines;              // scan line id per point
    bool mbHasLidarFrame = false;
    int mnLidarFrameId = 0;
    void PrepareLidarConstraints();   // before TrackLocalMap(): fill mvLidarConstraints
    void UpdateLidarMapAndDiagnose();  // after the pose is final: residuals + map update
    std::vector<LidarFeature> mCurLidarFeats;     // extracted features of this frame
    Eigen::Vector3d mfPrevLidarTwb;               // body position of the previous frame
    bool mfHavePrevLidarPose = false;

    // ------------------------------------------------------------------
    // One state, two observations.
    //   state        : Frame::GetImuPose() (T_wb) -- the pose ORB-SLAM3 maintains
    //   observation 1: visual ORB features <-> visual map  (ORB-SLAM3 itself)
    //   observation 2: LiDAR sweep <-> LiDAR local map    (scan-to-map registration)
    // Both maps are products of the *same* state and live in the same world frame,
    // so no frame bridging is needed. The LiDAR registration (a) certifies the
    // state for map maintenance and (b) takes over as the state source when the
    // visual tracking fails.
    // ------------------------------------------------------------------
    struct LidarObs
    {
        bool ok = false;
        Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
        int n_corr = 0;
        int n_iters = 0;
        double rms = 0.0;
        double dt_ms = 0.0;
        // degeneracy-aware correction: only the well conditioned DoFs of the
        // registration are trusted (the rest of a building sweep is free sliding)
        double xi_raw = -1.0;       // |correction| proposed by the registration
        double xi_kept = -1.0;      // |correction| after projecting out the free DoFs
        int n_strong = 0;           // number of constrained DoFs
        double cond = -1.0;         // lambda_min / lambda_max of the ICP normal equations
        Eigen::Matrix4d Twb_safe = Eigen::Matrix4d::Identity();   // Twb_pred * (kept part)
    };
    // Register the current sweep against the LiDAR local map starting from @p Twb_pred
    // (typically the state). Returns the observation of the same state.
    LidarObs LidarRegistration(const Eigen::Matrix4d &Twb_pred);
    LidarObs mLidarObs;                    // last registration result
    int mnLidarIcpOk = 0, mnLidarIcpFail = 0;
    int mnLidarFailStreak = 0;
    double mfLidarIcpRms = -1.0;
    // Map-insertion accounting. The insertion pose is a separate decision from
    // the tracked state (see UpdateLidarMapAndDiagnose), so both the disagreement
    // between them and the freeze rate have to be observable.
    int mnLidarInsertOk = 0, mnLidarInsertSkip = 0;
    double mfLidarInsertOffset = -1.0;    // |t_insert - t_state|, metres
    // Per-frame pose plausibility guard: how often the pose optimisation was
    // rejected for being physically impossible and the inertial prediction kept.
    int mnPoseGuardTrips = 0;

    // --- pose provenance instrumentation -----------------------------------
    // Records which branches actually set the frame pose this frame, so a jump
    // can be attributed to a code path instead of guessed at. Enabled by
    // default, silenced with ORB3_POSE_TRACE=0.
    void AppendPoseTrace(const char *tag);
    void LogPoseProvenance();          // once per processed frame, after Track()
    std::string mPoseTrace;            // tags of the branches that ran, in order
    cv::Mat mPrevCamCenter;            // camera centre of the previous frame
    int mPrevFrameId = -1;             // id of the frame that centre belongs to
    cv::Mat mPrevtcwb;                 // IMU position of that frame, derived from mTcw
    cv::Mat mPrevImuPosCached;         // GetImuPosition() of the previous frame
    int mPrevLastKFId = -1;            // anchor used by PredictStateIMU() last frame
    int mnJumpLogged = 0;
    // Correlation anchors for the remaining jump: the only mechanisms that can
    // move the whole map (and therefore the front-end's prediction anchor) at
    // once are the inertial-init / scale-refinement global similarity transform
    // and ResetFrameIMU(). Both are recorded as "frame id of last occurrence" so a
    // jump can be attributed by age.
    int mnFrameAtLastGtf = -1;         // last Map global-transform application
    int mnFrameAtLastResetImu = -1;    // last ResetFrameIMU()
    // Anchor position time series. Every frame sits within ~1.4 m of its own
    // keyframe anchor, yet consecutive frames can be 11 m apart -- so the anchor
    // itself must teleport. Log the anchor id and position whenever either
    // changes, which makes the teleport directly observable.
    // Single gate for every place that adopts a prediction anchor.
    bool AdoptAnchor(KeyFrame *pKF);
    void ReleaseAnchor();   // remembers where the anchor was before a reset
    cv::Mat mNullAnchorPos; // last anchor position across a reset
    // Pose produced by the LiDAR channel alone, independent of the visual map.
    // Needed before the visual map exists (monocular initialisation) and after a
    // visual failure, where mCurrentFrame.mTcw is empty and every LiDAR-side
    // function used to bail out.
    cv::Mat mLidarTwb;        // 4x4 body pose from the last successful registration
    bool mbLidarTwbValid = false;
    // The single pose source every LiDAR-side function evaluates a sweep at: the
    // tracked visual state when it exists, the LiDAR channel's own pose when it
    // does not (monocular initialisation, visual failure). Empty when neither
    // exists -- callers keep their pre-existing bail-out in that case.
    cv::Mat StateTwb();
    // Give the frame a body pose from the LiDAR channel when the visual one is
    // missing, so the LiDAR chain stays alive while vision has no map yet.
    void SeedPoseFromLidarOnly();
    int mnLidarPoseSeeds = 0;   // frames whose pose came from the LiDAR channel
    // Optimise the current frame from the LiDAR base with only the residuals that
    // still exist (LiDAR edges always, reprojection edges when there are matches).
    // Used instead of re-initialising when the visual side is weak.
    void OptimizeFrameFromLidarBase();
    int mnWeakFrames = 0;       // frames optimised from the LiDAR base alone
    int mnWeakKeyFrames = 0;    // keyframes created from such a frame
    // --- LiDAR owns the pose (non-inertial architecture) --------------------
    // The proven-clean channel is the LiDAR one (FAST-LIVO2 LIO-only: 8.01 cm max
    // step, 0 jumps; our lidar_only: 10.79-14.41 cm, 0 jumps), so the visual side
    // must not be allowed to *predict* the pose: it only refines a pose that the
    // registration already produced. These members support that.
    int mnLidarPoseInitOk = 0, mnLidarPoseInitFail = 0;  // per-frame LIO steps
    int mnMapSwitchesAvoided = 0;      // visual failures kept inside the same map
    // Set when this frame's pose already came from the LiDAR registration. Both
    // visual pose initialisers would otherwise overwrite it: TrackWithMotionModel()
    // starts from `mVelocity*mLastFrame.mTcw` (that path is skipped) and
    // TrackReferenceKeyFrame() starts from `mLastFrame.mTcw` (guarded on this flag).
    bool mbPoseFromLidarThisFrame = false;
    // Body pose of the frame that opened the monocular initialisation pair, in the
    // LiDAR world frame. The visual map is created in its own frame (pKFini = I),
    // so it is aligned onto this one right after initialisation.
    cv::Mat mLidarTwbInitRef;
    bool mbLidarTwbInitRefValid = false;
    int mnAnchorRejects = 0;
    int mnAnchorTeleports = 0;   // anchor pose changed after adoption           // keyframes refused as prediction anchor
    long long mPrevAnchorId = -1;
    cv::Mat mPrevAnchorPos;

    // --- inertial prediction provenance / bound ----------------------------
    // PredictStateIMU() has two mutually exclusive bases: mpLastKeyFrame when
    // mbMapUpdated, mLastFrame otherwise. Their poses are not identical (the
    // backend moves keyframes), and for the keyframe base t12 is the whole span
    // since that keyframe. Both facts are recorded so a jump can be attributed.
    std::string mPredBranch;           // "kf" / "frame" / "none"
    int mPredKfId = -1;
    double mPredT12 = -1.0;
    double mPredStep = -1.0;           // |predicted position - last frame position|
    int mnPredGuardTrips = 0;   // position bound tripped
    int mnVelGuardTrips = 0;    // velocity bound tripped
    cv::Mat BoundPredictedPosition(const cv::Mat &twb_pred);
    // Ring buffer of the last frames before a jump, so the divergence can be
    // read from data instead of guessed. Dumped when a step exceeds ORB3_JUMP_TH.
    struct FrameBlip {
        int id = -1; double t = 0, vnorm = -1, dprev = -1, dv = -1;
        double ba[3] = {0,0,0}, bg[3] = {0,0,0};
        int inl = 0, lidar_ok = 0, pred_is_kf = 0;
    };
    static const int mnBlipMax = 24;
    FrameBlip mBlip[24];
    int mBlipHead = 0, mBlipCount = 0;
    void PushBlip();
    void DumpBlips(const char *why);
    cv::Mat BoundPredictedVelocity(cv::Mat Vwb2);

    // LiDAR rescue: keep the visual state machine out of LOST when the LiDAR
    // observation still places the frame. See TryRescueWithLidar().
    bool TryRescueWithLidar();
    int mnLidarRescuesTried = 0;
    int mnLidarRescues = 0;
    static constexpr int mnRescueMinInliers = 30;
    int mnLidarGlobalTransformsApplied = 0;   // follow Map::mnGlobalTransformCount
    void DiagnoseLidarAlign();

    // --- LiDAR-aided monocular initialization: scale from the sweep -----------
    // Projects the current deskewed sweep into the camera at the current pose
    // estimate and writes metric depths into mCurrentFrame.mvDepth, sampled at the
    // UNDISTORTED keypoints (Camera::project() is a pure pinhole map, no distortion).
    // Returns the number of keypoints that received a valid depth.
    int FillLidarDepth();
    // Robust scale s such that s * depth_triangulated ~= depth_lidar, estimated on
    // the keypoints that are matched in the initializer pair and triangulated.
    // Returns the number of samples used for the estimate.
    int EstimateScaleFromLidar(const std::vector<int> &vMatches,
                               const std::vector<cv::Point3f> &vP3D,
                               const std::vector<float> &vDepthIni,
                               double &sOut, double &spreadOut);
    // second depth estimator (diagnostic): depth of the single nearest projected
    // LiDAR point within a tight radius -- isolates windowing errors from geometry
    std::vector<float> mvDepthNN;
    std::vector<float> mvDepthRay;   // raycast depth (merged with the sweep depth)
    std::vector<float> mvIniLidarDepth;   // LiDAR depth of mInitialFrame's keypoints
    int mnLidarScaleSamples = 0;          // diagnostics of the last estimate
    double mfLidarScale = -1.0;
    double mfLidarScaleSpread = -1.0;
    int mnLidarScaleApplied = 0;          // how many initializations were rescaled
    bool mbUseLidarInitScale = false;     // consume the LiDAR scale in CreateInitialMapMonocular
    float mfLidarInitMedianDepth = -1.f;  // metric median scene depth of the new map
    unsigned int mnLastKeyFrameId;
    unsigned int mnLastRelocFrameId;
    double mTimeStampLost;
    double time_recently_lost;

    unsigned int mnFirstFrameId;
    unsigned int mnInitialFrameId;
    unsigned int mnLastInitFrameId;

    bool mbCreatedMap;


    //Motion Model
    cv::Mat mVelocity;

    //Color order (true RGB, false BGR, ignored if grayscale)
    bool mbRGB;

    list<MapPoint*> mlpTemporalPoints;

    //int nMapChangeIndex;

    int mnNumDataset;

    ofstream f_track_stats;

    ofstream f_track_times;
    double mTime_PreIntIMU;
    double mTime_PosePred;
    double mTime_LocalMapTrack;
    double mTime_NewKF_Dec;

    GeometricCamera* mpCamera, *mpCamera2;

    int initID, lastID;

    cv::Mat mTlr;

public:
    cv::Mat mImRight;
};

} //namespace ORB_SLAM

#endif // TRACKING_H
