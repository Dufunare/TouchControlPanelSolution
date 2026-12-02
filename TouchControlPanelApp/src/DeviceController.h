#pragma once

#include <QObject>
#include <array>
#include <atomic>
#include <QTimer>
#include <QElapsedTimer>
#include <QString>
#include "TeleopExecutionPolicy.h"
#include <QtGlobal>

#include "DeviceStateQt.h"
#include "CommunicationBackend.h"
#include "TouchBackend.h"
#include "TeleopGeometry.h"
#include "ManualTeleop.h"
#include "OrientationConventionAudit.h"
#include "FixedAxisServoP.h"
#include "ServoPFlowGuard.h"
#include "ServoPFollowMetrics.h"
#include "CameraRebound.h"
#include "widgets/CameraWarningState.h"

#define DEVICE_CONTROLLER_POLL_INTERVAL_MS 33 // 仅 UI 约30FPS；OpenHaptics 采样保持独立高频调度
#define DEVICE_CONTROLLER_MOTION_INTERVAL_MS 33 // 33ms 为机械臂官方文档推荐的远程控制发送频率

class RelayStateClient;

class DeviceController : public QObject
{
    Q_OBJECT

public:
    explicit DeviceController(
        touchpanel::TouchBackend* backend,
        touchpanel::CommunicationBackend* communicationBackend,
        QObject* parent = nullptr);

    void setRelayStateClient(RelayStateClient* client);
    bool getTouchSnapshot(touchpanel::DeviceState& state) const;
    bool realMotionActive() const;
    QString servoPWorkspaceStatus() const;
    void applyPreviewCalibration(const touchpanel::teleop::Calibration& calibration,int user,int tool);
    void setManualPreviewMapping(const touchpanel::teleop::ManualAxisMap& mapping);

public slots:
    void setCameraReboundSettings(bool enabled,double thresholdMm,double distanceMm);
    void receiveCameraObservation(const QJsonObject& observation,qint64 receivedAtMs);
    void invalidateTeleopBaseline();
    void onRelayStateInvalidated();
    void checkTouchCalibration();
    // touch设备管理
    void initializeBackend();
    void startStreaming();
    void stopStreaming();
    void resetBackend();

    // tcp连接管理
    void connectTransit(const QString& ipOverride = QString(), quint16 portOverride = 0);
    void disconnectTransit();

    //机械比状态控制
    void powerOnRobot();
    void enableRobot();
    void disableRobot();
    void clearRobotError();
    void emergencyStopRobot();
    void startDragRobot();
    void stopDragRobot();
    void startTeleop();
    void startManualPreview();
    void startFixedAxisPosePreview();
    void captureOrientationEvidence();
    void probeRotationCandidate();
    void resetOrientationEvidence();
    void prepareSingleStep();
    void confirmSingleStep();
    void startContinuousServo();
    void startContinuousServoP();
    void startTranslationServoP();
    void stopTeleop();

signals:
    void deviceStateUpdated(const touchpanel::DeviceState& state);
    void servoPStatusChanged(const QString& status);
    void backendMessageChanged(const QString& message);

    void tcpConnectionChanged(bool connected);
    void robotStatusChanged(const QString& status);
    void tcpTxMessage(const QString& message);
    void tcpRxMessage(const QString& message);
    void singleStepConfirmationNeeded(const QString& summary);

private slots:
    void pollDeviceState();
    void onMotionTick();
    void handleRobotOperation(const QString& operation,bool success,const QString& detail);
    void handleInverseSolution(bool success,const std::array<double,6>& joints);
    void runContinuousTick();
    void runServoPTick();
    void monitorSingleStep();
    void haltRealMotion(const QString& cause);

private:
    void runCameraReboundTick(qint64 tickMs);
    touchpanel::teleop::CameraRebound m_cameraRebound;
    CameraWarningState m_cameraDistance;
    bool m_cameraReboundEnabled=true;
    bool m_reboundSixAxis=false;
    double m_cameraReboundDistanceMm=10.0;
    QString m_cameraFrame,m_consumedCameraFrame;
    void startServoP(bool sixAxis);
    RelayStateClient* m_relayStateClient = nullptr;
    touchpanel::teleop::Calibration m_calibration{};
    bool m_calibrationApplied=false;
    bool m_manualPreview=false;
    bool m_fixedAxisPosePreview=false;
    touchpanel::teleop::OrientationConventionAudit m_orientationAudit;
    std::uint64_t m_previewReleaseCounter=0;
    std::uint64_t m_fixedPreviewSession=0;
    int m_fixedPreviewUser=-1,m_fixedPreviewTool=-1;
    touchpanel::teleop::ManualAxisMap m_manualMap{};
    int m_calibrationUser=-1,m_calibrationTool=-1;
    std::uint64_t m_calibrationSessionEpoch=0,m_calibrationTouchEpoch=0;
    touchpanel::TouchBackend* m_backend = nullptr;
    touchpanel::CommunicationBackend* m_robotBackend = nullptr;
    QTimer m_pollTimer;
    QTimer m_motionTimer;
    QTimer m_statusTimer;
    QString m_lastServoPStatus;
    bool m_lastButtonPressed = false;
    bool m_motionBaselineReady = false;
    std::uint64_t m_clutchCalibrationEpoch=0;
    int m_modeQueryCooldownTicks = 0;
    int m_poseQueryCooldownTicks = 0;
    std::array<double, 3> m_touchOrigin{ 0.0, 0.0, 0.0 };
    std::array<double, 9> m_touchRotationOrigin{ 1,0,0,0,1,0,0,0,1 };
    std::array<double, 6> m_robotPoseOrigin{};
    std::array<double, 6> m_previewLast{};
    bool m_previewLastValid = false;
    std::array<double, 3> m_robotOrigin{ 0.0, 0.0, 0.0 };
    std::array<double, 3> m_lastSent{ 0.0, 0.0, 0.0 };
    bool m_hasLastSent = false;
    enum class RealMode { None, SingleStep, Continuous, CartesianServoP };
    std::atomic<RealMode> m_realMode{RealMode::None};
    bool m_stepPrepared=false;
    bool m_stepAwaitingReply=false;
    bool m_stepReplyAccepted=false;
    bool m_ikPending=false;
    bool m_motionCommandSent=false;
    touchpanel::teleop::FixedAxisServoP m_cartesianServoP;
    QElapsedTimer m_rotationLagTimer;
    touchpanel::teleop::ServoPFollowMetrics m_servoPFollowMetrics;
    QElapsedTimer m_servoPReleaseTimer;
    QElapsedTimer m_servoPStatsTimer;
    QElapsedTimer m_servoPTickTimer;
    QElapsedTimer m_servoPSendTimer;
    QElapsedTimer m_servoPTrackingHoldTimer;
    QElapsedTimer m_servoPTrackingLogTimer;
    bool m_servoPTrackingHolding=false;
    bool m_servoPFeedbackHolding=false;
    qint64 m_servoPMaxTickGapMs=0;
    qint64 m_servoPMaxSendUs=0;
    qint64 m_servoPTotalSendUs=0;
    int m_servoPSendSamples=0;
    std::uint64_t m_servoPLastStateSeq=0;
    std::uint64_t m_servoPLastReleaseCounter=0;
    int m_servoPSentPackets=0;
    std::array<double,6> m_lastServoPCartesianTarget{};
    bool m_servoPHasTarget=false;
    bool m_servoPWorkspaceBlocked=false;
    int m_servoPWorkspaceAxis=-1;
    unsigned m_servoPWallMask=0;
    QElapsedTimer m_servoPWorkspaceLogTimer;
    QElapsedTimer m_servoPWallLogTimer;
    bool m_haveServoTarget=false;
    bool m_clutchRangeSaturated=false;
    std::array<double,6> m_latestServoTarget{};
    bool m_continuousStopping=false;
    bool m_stopReplyAccepted=false;
    int m_releaseTicks=0;
    int m_invalidTouchTicks=0;
    int m_staleTouchTicks=0;
    std::uint64_t m_lastTouchSampleCounter=0;
    int m_ikQueries=0,m_ikAccepted=0,m_servoCommands=0;
    int m_ikRttSumMs=0,m_ikRttMaxMs=0,m_ikRttSamples=0;
    QElapsedTimer m_stopTimer;
    QElapsedTimer m_continuousStatsTimer;
    int m_motionUser=-1,m_motionTool=-1;
    std::uint64_t m_motionSession=0;
    std::array<double,6> m_ikJointOrigin{};
    std::array<double,6> m_stepExpectedStart{};
    touchpanel::teleop::StepProposal m_stepProposal{};
    QElapsedTimer m_stepTimer;
    QElapsedTimer m_ikTimer;
    QElapsedTimer m_servoTime;
    std::uint64_t m_stepStartSeq=0;
    std::uint64_t m_stepLastArrivalSeq=0;
    int m_stepArrivalStableSamples=0;
    bool m_singleStepVerified=false;
    std::uint64_t m_verifiedStepSession=0;
};
