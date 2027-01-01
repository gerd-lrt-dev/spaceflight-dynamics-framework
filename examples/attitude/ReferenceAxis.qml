import QtQuick
import QtQuick3D

// The shaft and tip point along local +Y. The label stays facing the viewer.
Node {
    id: axis
    required property color tint
    required property string label
    required property Camera viewer

    DefaultMaterial {
        id: ink
        lighting: DefaultMaterial.NoLighting
        diffuseColor: axis.tint
    }
    Model {
        source: "#Cylinder"
        position: Qt.vector3d(0, 98, 0)
        scale: Qt.vector3d(0.016, 1.96, 0.016)
        materials: [ink]
    }
    Model {
        source: "#Cone"
        position: Qt.vector3d(0, 196, 0)
        scale: Qt.vector3d(0.105, 0.2, 0.105)
        materials: [ink]
    }
    Node {
        y: 240
        rotation: axis.rotation.inverted().times(axis.viewer.sceneRotation)
        Text {
            x: -width / 2
            y: -height / 2
            text: axis.label
            color: axis.tint
            font.pixelSize: 16
            font.bold: true
        }
    }
}
