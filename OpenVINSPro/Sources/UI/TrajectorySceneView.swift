import SceneKit
import SwiftUI
import UIKit

enum TrajectoryViewMode: String, CaseIterable, Identifiable {
    case free3D = "3D"
    case topXY = "XY俯视"
    case sideXZ = "XZ侧视"

    var id: String { rawValue }
}

struct TrajectorySceneView: UIViewRepresentable {
    let trajectory: [TrajPose]
    let slamPoints: [[Double]]
    let activePose: TrajPose?
    let livePos: [Double]?
    let liveQuat: [Double]?
    let viewMode: TrajectoryViewMode
    let showSlamPoints: Bool
    let followPose: Bool
    let resetToken: Int

    func makeCoordinator() -> Coordinator {
        Coordinator()
    }

    func makeUIView(context: Context) -> SCNView {
        let scnView = SCNView(frame: .zero)
        scnView.backgroundColor = UIColor(red: 0.03, green: 0.05, blue: 0.09, alpha: 1.0)
        scnView.antialiasingMode = .multisampling4X
        scnView.allowsCameraControl = true
        scnView.autoenablesDefaultLighting = false
        scnView.rendersContinuously = false
        scnView.preferredFramesPerSecond = 30

        let scene = SCNScene()
        scnView.scene = scene

        // Ambient + directional lights
        let ambNode = SCNNode()
        ambNode.light = SCNLight()
        ambNode.light?.type = .ambient
        ambNode.light?.color = UIColor(white: 0.65, alpha: 1.0)
        scene.rootNode.addChildNode(ambNode)

        let dirNode = SCNNode()
        dirNode.light = SCNLight()
        dirNode.light?.type = .directional
        dirNode.light?.color = UIColor(white: 0.85, alpha: 1.0)
        dirNode.eulerAngles = SCNVector3(-Float.pi / 3, Float.pi / 4, 0)
        scene.rootNode.addChildNode(dirNode)

        // Camera node
        let camNode = SCNNode()
        camNode.camera = SCNCamera()
        camNode.camera?.zNear = 0.02
        camNode.camera?.zFar = 250.0
        camNode.camera?.fieldOfView = 52
        camNode.position = SCNVector3(1.6, 1.8, 2.0)
        camNode.look(at: SCNVector3(0, 0, 0))
        scene.rootNode.addChildNode(camNode)
        scnView.pointOfView = camNode

        // OpenVINS Z-up world container rotated -90 deg around X into SceneKit Y-up:
        // (x, y, z)_OV -> (x, z, -y)_SCN (right-handed, det = +1, +Z_OV points UP!)
        let ovWorld = SCNNode()
        ovWorld.name = "ovWorld"
        ovWorld.eulerAngles = SCNVector3(-Float.pi / 2.0, 0, 0)
        scene.rootNode.addChildNode(ovWorld)

        // Floor grid on z = 0 (0.5m cells, +-6m)
        ovWorld.addChildNode(Self.makeFloorGridNode(halfExtent: 6.0, step: 0.5))
        // World origin RGB axes
        ovWorld.addChildNode(Self.makeAxesNode(length: 0.5, radius: 0.009))

        // Start marker (emerald sphere)
        let startSphere = SCNSphere(radius: 0.032)
        startSphere.firstMaterial?.diffuse.contents = UIColor(red: 0.13, green: 0.77, blue: 0.37, alpha: 1.0)
        startSphere.firstMaterial?.lightingModel = .constant
        let startNode = SCNNode(geometry: startSphere)
        startNode.isHidden = true
        ovWorld.addChildNode(startNode)

        // Dynamic nodes
        let trajNode = SCNNode()
        let shadowNode = SCNNode()
        let slamNode = SCNNode()
        ovWorld.addChildNode(shadowNode)
        ovWorld.addChildNode(trajNode)
        ovWorld.addChildNode(slamNode)

        // 6-DoF iPhone body + IMU RGB axes + rear camera frustum (-Z_imu)
        let poseNode = Self.makeDevicePoseNode()
        poseNode.isHidden = true
        ovWorld.addChildNode(poseNode)

        context.coordinator.scnView = scnView
        context.coordinator.camNode = camNode
        context.coordinator.ovWorld = ovWorld
        context.coordinator.startNode = startNode
        context.coordinator.trajNode = trajNode
        context.coordinator.shadowNode = shadowNode
        context.coordinator.slamNode = slamNode
        context.coordinator.poseNode = poseNode
        context.coordinator.applyViewMode(viewMode, targetOV: SCNVector3(0, 0, 0), span: 2.2)
        return scnView
    }

    func updateUIView(_ uiView: SCNView, context: Context) {
        let c = context.coordinator

        // Determine current displayed pose (replay activePose takes precedence over live)
        let curPos: SCNVector3?
        let curQuat: SCNQuaternion?
        if let ap = activePose {
            curPos = SCNVector3(Float(ap.x), Float(ap.y), Float(ap.z))
            curQuat = SCNQuaternion(Float(ap.qx), Float(ap.qy), Float(ap.qz), Float(ap.qw))
        } else if let lp = livePos, lp.count >= 3, let lq = liveQuat, lq.count >= 4 {
            curPos = SCNVector3(Float(lp[0]), Float(lp[1]), Float(lp[2]))
            curQuat = SCNQuaternion(Float(lq[0]), Float(lq[1]), Float(lq[2]), Float(lq[3]))
        } else if let last = trajectory.last {
            curPos = SCNVector3(Float(last.x), Float(last.y), Float(last.z))
            curQuat = SCNQuaternion(Float(last.qx), Float(last.qy), Float(last.qz), Float(last.qw))
        } else {
            curPos = nil
            curQuat = nil
        }

        // Update trajectory polyline only when count or endpoints changed
        let count = trajectory.count
        let firstT = trajectory.first?.timestamp ?? -1
        let lastT = trajectory.last?.timestamp ?? -1
        if count != c.lastTrajCount || firstT != c.lastFirstT || lastT != c.lastLastT {
            c.lastTrajCount = count
            c.lastFirstT = firstT
            c.lastLastT = lastT

            if count >= 2 {
                let strideStep = max(1, count / 1800)
                var pts: [SCNVector3] = []
                var shadowPts: [SCNVector3] = []
                pts.reserveCapacity(count / strideStep + 2)
                shadowPts.reserveCapacity(count / strideStep + 2)

                var idx = 0
                while idx < count {
                    let p = trajectory[idx]
                    pts.append(SCNVector3(Float(p.x), Float(p.y), Float(p.z)))
                    shadowPts.append(SCNVector3(Float(p.x), Float(p.y), 0.002))
                    idx += strideStep
                }
                if let last = trajectory.last, (count - 1) % strideStep != 0 {
                    pts.append(SCNVector3(Float(last.x), Float(last.y), Float(last.z)))
                    shadowPts.append(SCNVector3(Float(last.x), Float(last.y), 0.002))
                }

                c.trajNode?.geometry = Self.makePolylineGeometry(
                    points: pts,
                    color: UIColor(red: 0.22, green: 0.74, blue: 0.97, alpha: 1.0)
                )
                c.shadowNode?.geometry = Self.makePolylineGeometry(
                    points: shadowPts,
                    color: UIColor(red: 0.22, green: 0.74, blue: 0.97, alpha: 0.22)
                )
            } else {
                c.trajNode?.geometry = nil
                c.shadowNode?.geometry = nil
            }

            if let first = trajectory.first {
                c.startNode?.position = SCNVector3(Float(first.x), Float(first.y), Float(first.z))
                c.startNode?.isHidden = false
            } else {
                c.startNode?.isHidden = true
            }
        }

        // Update 3D SLAM point cloud
        if showSlamPoints && !slamPoints.isEmpty {
            let pts: [SCNVector3] = slamPoints.compactMap { arr in
                guard arr.count >= 3 else { return nil }
                return SCNVector3(Float(arr[0]), Float(arr[1]), Float(arr[2]))
            }
            c.slamNode?.geometry = Self.makePointCloudGeometry(
                points: pts,
                color: UIColor(red: 0.40, green: 0.91, blue: 0.98, alpha: 0.85)
            )
            c.slamNode?.isHidden = false
        } else {
            c.slamNode?.isHidden = true
        }

        // Update 6-DoF Pose gizmo
        if let p = curPos, let q = curQuat {
            c.poseNode?.position = p
            c.poseNode?.orientation = q
            c.poseNode?.isHidden = false
        } else {
            c.poseNode?.isHidden = true
        }

        // Handle camera mode switch or reset
        let needsCameraUpdate = (viewMode != c.lastViewMode) || (resetToken != c.lastResetToken)
        if needsCameraUpdate {
            c.lastViewMode = viewMode
            c.lastResetToken = resetToken
            let target = curPos ?? SCNVector3(0, 0, 0)
            let span = Self.estimateSpan(trajectory: trajectory)
            c.applyViewMode(viewMode, targetOV: target, span: span)
        } else if followPose, let p = curPos {
            c.followTarget(targetOV: p, viewMode: viewMode)
        }
    }

    // MARK: - SceneKit Geometry Builders
    private static func estimateSpan(trajectory: [TrajPose]) -> Float {
        guard !trajectory.isEmpty else { return 2.2 }
        var minX = Float.greatestFiniteMagnitude, maxX = -Float.greatestFiniteMagnitude
        var minY = Float.greatestFiniteMagnitude, maxY = -Float.greatestFiniteMagnitude
        var minZ = Float.greatestFiniteMagnitude, maxZ = -Float.greatestFiniteMagnitude
        for p in trajectory {
            let x = Float(p.x), y = Float(p.y), z = Float(p.z)
            if x < minX { minX = x }; if x > maxX { maxX = x }
            if y < minY { minY = y }; if y > maxY { maxY = y }
            if z < minZ { minZ = z }; if z > maxZ { maxZ = z }
        }
        return max(1.8, max(maxX - minX, max(maxY - minY, maxZ - minZ)) * 1.45)
    }

    private static func makePolylineGeometry(points: [SCNVector3], color: UIColor) -> SCNGeometry? {
        guard points.count >= 2 else { return nil }
        let src = SCNGeometrySource(vertices: points)
        var indices: [Int32] = []
        indices.reserveCapacity((points.count - 1) * 2)
        for i in 0 ..< (points.count - 1) {
            indices.append(Int32(i))
            indices.append(Int32(i + 1))
        }
        let elem = SCNGeometryElement(indices: indices, primitiveType: .line)
        let geom = SCNGeometry(sources: [src], elements: [elem])
        let mat = SCNMaterial()
        mat.diffuse.contents = color
        mat.lightingModel = .constant
        mat.isDoubleSided = true
        geom.materials = [mat]
        return geom
    }

    private static func makePointCloudGeometry(points: [SCNVector3], color: UIColor) -> SCNGeometry? {
        guard !points.isEmpty else { return nil }
        let src = SCNGeometrySource(vertices: points)
        let indices = (0 ..< points.count).map { Int32($0) }
        let elem = SCNGeometryElement(indices: indices, primitiveType: .point)
        elem.pointSize = 4.5
        elem.minimumPointScreenSpaceRadius = 2.0
        elem.maximumPointScreenSpaceRadius = 6.0
        let geom = SCNGeometry(sources: [src], elements: [elem])
        let mat = SCNMaterial()
        mat.diffuse.contents = color
        mat.lightingModel = .constant
        geom.materials = [mat]
        return geom
    }

    private static func makeFloorGridNode(halfExtent: Float, step: Float) -> SCNNode {
        var verts: [SCNVector3] = []
        var indices: [Int32] = []
        let n = Int(round(halfExtent / step))
        var k: Int32 = 0
        for i in -n ... n {
            let v = Float(i) * step
            verts.append(SCNVector3(-halfExtent, v, 0))
            verts.append(SCNVector3(halfExtent, v, 0))
            indices.append(k); indices.append(k + 1); k += 2

            verts.append(SCNVector3(v, -halfExtent, 0))
            verts.append(SCNVector3(v, halfExtent, 0))
            indices.append(k); indices.append(k + 1); k += 2
        }
        let src = SCNGeometrySource(vertices: verts)
        let elem = SCNGeometryElement(indices: indices, primitiveType: .line)
        let geom = SCNGeometry(sources: [src], elements: [elem])
        let mat = SCNMaterial()
        mat.diffuse.contents = UIColor(red: 0.20, green: 0.27, blue: 0.38, alpha: 0.45)
        mat.lightingModel = .constant
        geom.materials = [mat]
        return SCNNode(geometry: geom)
    }

    private static func makeAxesNode(length: Float, radius: Float) -> SCNNode {
        let root = SCNNode()

        // +X Red
        let xCyl = SCNCylinder(radius: CGFloat(radius), height: CGFloat(length))
        xCyl.firstMaterial?.diffuse.contents = UIColor(red: 0.94, green: 0.27, blue: 0.27, alpha: 1)
        xCyl.firstMaterial?.lightingModel = .constant
        let xNode = SCNNode(geometry: xCyl)
        xNode.eulerAngles = SCNVector3(0, 0, -Float.pi / 2)
        xNode.position = SCNVector3(length / 2, 0, 0)
        root.addChildNode(xNode)

        // +Y Green
        let yCyl = SCNCylinder(radius: CGFloat(radius), height: CGFloat(length))
        yCyl.firstMaterial?.diffuse.contents = UIColor(red: 0.13, green: 0.77, blue: 0.37, alpha: 1)
        yCyl.firstMaterial?.lightingModel = .constant
        let yNode = SCNNode(geometry: yCyl)
        yNode.position = SCNVector3(0, length / 2, 0)
        root.addChildNode(yNode)

        // +Z Blue
        let zCyl = SCNCylinder(radius: CGFloat(radius), height: CGFloat(length))
        zCyl.firstMaterial?.diffuse.contents = UIColor(red: 0.23, green: 0.51, blue: 0.96, alpha: 1)
        zCyl.firstMaterial?.lightingModel = .constant
        let zNode = SCNNode(geometry: zCyl)
        zNode.eulerAngles = SCNVector3(Float.pi / 2, 0, 0)
        zNode.position = SCNVector3(0, 0, length / 2)
        root.addChildNode(zNode)

        return root
    }

    private static func makeDevicePoseNode() -> SCNNode {
        let node = SCNNode()

        // Miniature iPhone 15 Pro body (71mm x 146mm x 9mm in IMU frame: +X right, +Y top, +Z out of screen)
        let box = SCNBox(width: 0.072, height: 0.147, length: 0.009, chamferRadius: 0.004)
        let bodyMat = SCNMaterial()
        bodyMat.diffuse.contents = UIColor(red: 0.18, green: 0.23, blue: 0.32, alpha: 0.95)
        bodyMat.specular.contents = UIColor.white
        box.materials = [bodyMat]
        node.addChildNode(SCNNode(geometry: box))

        // Local IMU RGB axes
        node.addChildNode(makeAxesNode(length: 0.20, radius: 0.006))

        // Amber rear-camera optical direction pyramid (-Z_imu points out the back of iPhone)
        let cone = SCNCone(topRadius: 0.006, bottomRadius: 0.055, height: 0.18)
        let coneMat = SCNMaterial()
        coneMat.diffuse.contents = UIColor(red: 0.96, green: 0.62, blue: 0.04, alpha: 0.35)
        coneMat.lightingModel = .constant
        coneMat.isDoubleSided = true
        cone.materials = [coneMat]
        let coneNode = SCNNode(geometry: cone)
        coneNode.eulerAngles = SCNVector3(-Float.pi / 2, 0, 0)
        coneNode.position = SCNVector3(0, 0, -0.095)
        node.addChildNode(coneNode)

        return node
    }

    // MARK: - Coordinator
    final class Coordinator {
        weak var scnView: SCNView?
        var camNode: SCNNode?
        var ovWorld: SCNNode?
        var startNode: SCNNode?
        var trajNode: SCNNode?
        var shadowNode: SCNNode?
        var slamNode: SCNNode?
        var poseNode: SCNNode?

        var lastTrajCount: Int = -1
        var lastFirstT: Double = -1
        var lastLastT: Double = -1
        var lastViewMode: TrajectoryViewMode = .free3D
        var lastResetToken: Int = -1

        /// Convert OpenVINS (x, y, z) to SceneKit Y-up (x, z, -y)
        private func toSceneKit(_ ov: SCNVector3) -> SCNVector3 {
            SCNVector3(ov.x, ov.z, -ov.y)
        }

        func applyViewMode(_ mode: TrajectoryViewMode, targetOV: SCNVector3, span: Float) {
            guard let cam = scnView?.pointOfView ?? camNode else { return }
            let t = toSceneKit(targetOV)
            let d = max(1.6, span)

            SCNTransaction.begin()
            SCNTransaction.animationDuration = 0.25
            switch mode {
            case .free3D:
                cam.camera?.usesOrthographicProjection = false
                cam.position = SCNVector3(t.x + d * 0.72, t.y + d * 0.78, t.z + d * 0.85)
                cam.look(at: t, up: SCNVector3(0, 1, 0), localFront: SCNVector3(0, 0, -1))
            case .topXY:
                cam.camera?.usesOrthographicProjection = false
                cam.position = SCNVector3(t.x, t.y + d * 1.45, t.z + 0.001)
                cam.look(at: t, up: SCNVector3(0, 0, -1), localFront: SCNVector3(0, 0, -1))
            case .sideXZ:
                cam.camera?.usesOrthographicProjection = false
                cam.position = SCNVector3(t.x, t.y + 0.05, t.z + d * 1.35)
                cam.look(at: t, up: SCNVector3(0, 1, 0), localFront: SCNVector3(0, 0, -1))
            }
            SCNTransaction.commit()
        }

        func followTarget(targetOV: SCNVector3, viewMode: TrajectoryViewMode) {
            guard let cam = scnView?.pointOfView ?? camNode else { return }
            let t = toSceneKit(targetOV)
            switch viewMode {
            case .free3D:
                cam.position = SCNVector3(t.x + 1.4, t.y + 1.4, t.z + 1.6)
                cam.look(at: t, up: SCNVector3(0, 1, 0), localFront: SCNVector3(0, 0, -1))
            case .topXY:
                cam.position = SCNVector3(t.x, t.y + 2.4, t.z + 0.001)
                cam.look(at: t, up: SCNVector3(0, 0, -1), localFront: SCNVector3(0, 0, -1))
            case .sideXZ:
                cam.position = SCNVector3(t.x, t.y + 0.05, t.z + 2.4)
                cam.look(at: t, up: SCNVector3(0, 1, 0), localFront: SCNVector3(0, 0, -1))
            }
        }
    }
}
