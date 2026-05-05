#include "posemanager.h"
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>

PoseManager::PoseManager(QObject* parent)
    : QObject(parent)
    , m_coordTransform(nullptr)
{
}

PoseManager::~PoseManager()
{
}

void PoseManager::setCoordinateTransform(CoordinateTransform* transform)
{
    m_coordTransform = transform;
}

void PoseManager::addPose(const QString& name, const Pose6D& pose, const QString& frame)
{
    PoseInfo info;
    info.pose = pose;
    info.frame = frame;
    m_poses[name] = info;
    emit poseAdded(name);
}

void PoseManager::removePose(const QString& name)
{
    if (m_poses.remove(name) > 0) {
        emit poseRemoved(name);
    }
}

void PoseManager::updatePose(const QString& name, const Pose6D& pose)
{
    if (m_poses.contains(name)) {
        m_poses[name].pose = pose;
        emit poseUpdated(name);
    }
}

Pose6D PoseManager::getPose(const QString& name, const QString& targetFrame) const
{
    if (!m_poses.contains(name)) {
        return Pose6D();
    }

    const PoseInfo& info = m_poses[name];
    if (targetFrame.isEmpty() || targetFrame == info.frame || !m_coordTransform) {
        return info.pose;
    }

    return m_coordTransform->transformPose(info.pose, info.frame, targetFrame);
}

QList<QString> PoseManager::getPoseNames() const
{
    return m_poses.keys();
}

bool PoseManager::hasPose(const QString& name) const
{
    return m_poses.contains(name);
}

Pose6D PoseManager::composePoses(const Pose6D& pose1, const Pose6D& pose2) const
{
    Eigen::Affine3d t1 = pose1.toAffine3d();
    Eigen::Affine3d t2 = pose2.toAffine3d();
    Eigen::Affine3d result = t1 * t2;
    return Pose6D::fromAffine3d(result);
}

Pose6D PoseManager::invertPose(const Pose6D& pose) const
{
    Eigen::Affine3d transform = pose.toAffine3d();
    Eigen::Affine3d inverted = transform.inverse();
    return Pose6D::fromAffine3d(inverted);
}

void PoseManager::savePoses(const QString& filename)
{
    QJsonObject root;
    QJsonArray posesArray;

    for (auto it = m_poses.begin(); it != m_poses.end(); ++it) {
        QJsonObject poseObj;
        poseObj["name"] = it.key();
        poseObj["frame"] = it.value().frame;
        poseObj["x"] = it.value().pose.x;
        poseObj["y"] = it.value().pose.y;
        poseObj["z"] = it.value().pose.z;
        poseObj["rx"] = it.value().pose.rx;
        poseObj["ry"] = it.value().pose.ry;
        poseObj["rz"] = it.value().pose.rz;
        posesArray.append(poseObj);
    }

    root["poses"] = posesArray;

    QFile file(filename);
    if (file.open(QIODevice::WriteOnly)) {
        QJsonDocument doc(root);
        file.write(doc.toJson());
        file.close();
    }
}

void PoseManager::loadPoses(const QString& filename)
{
    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly)) {
        return;
    }

    QJsonDocument doc = QJsonDocument::fromJson(file.readAll());
    file.close();

    if (!doc.isObject()) {
        return;
    }

    QJsonObject root = doc.object();
    if (!root.contains("poses")) {
        return;
    }

    QJsonArray posesArray = root["poses"].toArray();
    for (const QJsonValue& value : posesArray) {
        QJsonObject poseObj = value.toObject();
        QString name = poseObj["name"].toString();
        QString frame = poseObj["frame"].toString();
        Pose6D pose;
        pose.x = poseObj["x"].toDouble();
        pose.y = poseObj["y"].toDouble();
        pose.z = poseObj["z"].toDouble();
        pose.rx = poseObj["rx"].toDouble();
        pose.ry = poseObj["ry"].toDouble();
        pose.rz = poseObj["rz"].toDouble();
        addPose(name, pose, frame);
    }
}
