#pragma once

#include "common.h"
#include "coordinatetransform.h"
#include <QObject>
#include <QVector>

class PoseManager : public QObject
{
    Q_OBJECT

public:
    explicit PoseManager(QObject* parent = nullptr);
    ~PoseManager();

    void setCoordinateTransform(CoordinateTransform* transform);

    void addPose(const QString& name, const Pose6D& pose, const QString& frame = "world");
    void removePose(const QString& name);
    void updatePose(const QString& name, const Pose6D& pose);
    Pose6D getPose(const QString& name, const QString& targetFrame = "") const;

    QList<QString> getPoseNames() const;
    bool hasPose(const QString& name) const;

    Pose6D composePoses(const Pose6D& pose1, const Pose6D& pose2) const;
    Pose6D invertPose(const Pose6D& pose) const;

    void savePoses(const QString& filename);
    void loadPoses(const QString& filename);

signals:
    void poseAdded(const QString& name);
    void poseRemoved(const QString& name);
    void poseUpdated(const QString& name);

private:
    struct PoseInfo {
        Pose6D pose;
        QString frame;
    };

    CoordinateTransform* m_coordTransform;
    QMap<QString, PoseInfo> m_poses;
};
