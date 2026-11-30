#pragma once
#include <QJsonObject>
#include <QString>
#include <chrono>
#include <cmath>

// GUI-only observation policy; never authorizes motion. All timing is local
// steady time plus the relay-reported age, including cross-thread queue delay.
class CameraWarningState {
public:
    static qint64 nowMs() {return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();}
    static double checkedThreshold(double mm) {
        return std::isfinite(mm) && mm>=1 && mm<=500 ? mm : 30;
    }
    double threshold() const {return m_threshold;}
    void setThreshold(double mm,qint64 now) {
        m_threshold=checkedThreshold(mm);
        m_warningUntil=0; // Manual correction must take effect immediately.
        if(fresh(now)&&m_gap<=m_threshold)m_warningUntil=now+2000;
    }
    void receive(const QJsonObject& observation,qint64 receivedAt,qint64 now) {
        m_valid=false;
        const bool motionDepth=observation.value("distance_kind").toString()=="optical_axis_depth" ||
            observation.value("method").toString()=="robot_motion_optical_flow";
        if(motionDepth || observation.contains("gap_mm")) {
            if(m_depthMode!=motionDepth)m_warningUntil=0;
            m_depthMode=motionDepth;
        }
        m_reason=observation.value("reason").toString();
        m_fitMethod=observation.value("fit_method").toString();
        m_flowInliers=observation.value("flow_inliers").toInt();
        m_tracked=observation.value("tracked_points").toInt();
        m_axial=observation.value("axial_baseline_mm").toDouble();
        m_lateral=observation.value("lateral_baseline_mm").toDouble();
        m_residual=observation.value("fit_residual_px").toDouble();
        m_attempts=observation.value("reference_attempts").toInt();
        if(m_reason.isEmpty())m_reason=QStringLiteral("stale_or_missing");
        const auto gap=observation.value(m_depthMode?"depth_mm":"gap_mm");
        const auto age=observation.value("age_ms");
        if(observation.value("valid")!=true)return;
        if(!gap.isDouble() || !age.isDouble() ||
           !std::isfinite(gap.toDouble()) || !std::isfinite(age.toDouble()) ||
           (m_depthMode&&gap.toDouble()<=0) ||
           age.toDouble()<0 || age.toDouble()>250 || receivedAt<=0 || receivedAt>now ||
           now-receivedAt>250){m_reason=QStringLiteral("stale_or_missing");return;}
        m_support=observation.value("support_points").toInt();
        if(m_depthMode && m_support<5){m_reason=QStringLiteral("weak_depth_support");return;}
        // Age is rounded UP so conversion cannot make old data younger.
        m_sampleAt=receivedAt-static_cast<qint64>(std::ceil(age.toDouble()));
        m_gap=gap.toDouble();m_valid=true;
        if(fresh(now)&&m_gap<=m_threshold)m_warningUntil=now+2000;
    }
    bool fresh(qint64 now) const {return m_valid && now>=m_sampleAt && now-m_sampleAt<=250;}
    bool warning(qint64 now) const {return (fresh(now)&&m_gap<=m_threshold)||now<m_warningUntil;}
    QString text(qint64 now) const {
        const QString distance=fresh(now)?
            (m_depthMode?QStringLiteral("估计光轴深度 %1 mm（%2 点）").arg(m_gap,0,'f',1).arg(m_support):
                         QStringLiteral("估计间隙 %1 mm").arg(m_gap,0,'f',1)):
            QStringLiteral("距离未知 / %1").arg(m_valid?QStringLiteral("观测已过期"):reasonText());
        const QString state=warning(now)?(fresh(now)&&m_gap<=m_threshold?
            (m_depthMode?QStringLiteral("估计深度过近"):QStringLiteral("距离过近")):
            QStringLiteral("近期过近提示")):QStringLiteral("仅观察");
        const QString type=m_depthMode?QStringLiteral("深度阈值"):QStringLiteral("警示阈值");
        QString display=QStringLiteral("%1 · %2\n%3 %4 mm · 仅视觉参考，不触发自动运动")
            .arg(state,distance,type).arg(m_threshold,0,'f',1);
        if(m_depthMode && m_attempts>0 && (fresh(now)||!m_valid)){
            const QString fit=m_fitMethod=="local_scale"?QStringLiteral("局部尺度"):
                m_fitMethod=="epipole"?QStringLiteral("扩张中心"):QStringLiteral("未拟合");
            display+=QStringLiteral("\n%1 · 轴向 %2 / 横向 %3 mm · 光流 %4/%5 · 残差 %6 px · %7 次")
                .arg(fit).arg(m_axial,0,'f',1).arg(m_lateral,0,'f',1)
                .arg(m_flowInliers).arg(m_tracked).arg(m_residual,0,'f',1).arg(m_attempts);
        }
        return display;
    }
private:
    QString reasonText() const {
        if(m_reason=="disabled")return QStringLiteral("观测未启用");
        if(m_reason=="invalid_motion_depth_config")return QStringLiteral("安装方向配置无效");
        if(m_reason=="robot_pose_unavailable")return QStringLiteral("无可配对的机器人实测位姿");
        if(m_reason=="waiting_for_motion"||m_reason=="waiting_for_axial_baseline"||
           m_reason=="insufficient_axial_motion")return QStringLiteral("等待足够的轴向实际位移");
        if(m_reason=="rotation_or_axis_motion_required")return QStringLiteral("姿态变化过大，等待稳定平移");
        if(m_reason=="insufficient_texture"||m_reason=="insufficient_flow")
            return QStringLiteral("可跟踪纹理不足");
        if(m_reason=="motion_direction_mismatch")return QStringLiteral("图像缩放与实测轴向方向相反，请检查相机安装轴");
        if(m_reason=="inconsistent_flow")return QStringLiteral("光流一致性不足");
        if(m_reason=="degenerate_flow"||m_reason=="unstable_focus")return QStringLiteral("扩张中心几何条件不足");
        if(m_reason=="weak_depth_support"||m_reason=="no_supported_depth_patch")
            return QStringLiteral("局部深度支持不足");
        if(m_reason=="frame_too_old"||m_reason=="stale_or_missing")
            return QStringLiteral("观测已失效或过期");
        if(m_reason=="motion_depth_processing_error"||m_reason=="observation_processing_error")
            return QStringLiteral("图像处理失败");
        return m_reason.isEmpty()?QStringLiteral("尚无观测"):m_reason;
    }
    double m_threshold=30,m_gap=0;
    bool m_valid=false,m_depthMode=false;
    int m_support=0,m_flowInliers=0,m_tracked=0,m_attempts=0;
    double m_axial=0,m_lateral=0,m_residual=0;
    QString m_reason,m_fitMethod;
    qint64 m_sampleAt=0,m_warningUntil=0;
};
