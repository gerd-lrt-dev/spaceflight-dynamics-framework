pragma ComponentBehavior: Bound

import QtQuick
import QtQuick3D

// Built in renderer coordinates. The nose points along -Z, the wing along +X.
Node {
    id: body

    readonly property quaternion alongBodyX: Qt.quaternion(Math.SQRT1_2, -Math.SQRT1_2, 0, 0)

    PrincipledMaterial { id: shell; baseColor: "#c5d5e7"; roughness: 0.6 }
    PrincipledMaterial { id: frame; baseColor: "#40546e"; roughness: 0.6 }
    PrincipledMaterial { id: copper; baseColor: "#ff8c32"; roughness: 0.5 }
    PrincipledMaterial { id: cell; baseColor: "#205caa"; roughness: 0.45 }

    Model {
        source: "#Cube"
        scale: Qt.vector3d(0.68, 0.56, 1.18)
        materials: [shell]
    }
    Model {
        source: "#Cylinder"
        rotation: body.alongBodyX
        z: -61
        scale: Qt.vector3d(0.58, 0.1, 0.58)
        materials: [frame]
    }
    Model {
        source: "#Cone"
        rotation: body.alongBodyX
        z: -66
        scale: Qt.vector3d(0.58, 0.70, 0.58)
        materials: [copper]
    }

    // A dark collar and a short bell at the aft end.
    Model {
        source: "#Cube"
        z: 47
        scale: Qt.vector3d(0.71, 0.59, 0.14)
        materials: [frame]
    }
    Model {
        source: "#Cylinder"
        rotation: body.alongBodyX
        z: 69
        scale: Qt.vector3d(0.38, 0.2, 0.38)
        materials: [frame]
    }
    Model {
        source: "#Cone"
        rotation: body.alongBodyX
        z: 94
        scale: Qt.vector3d(0.54, 0.47, 0.54)
        materials: [frame]
    }

    // One panel, with cells on the top face only, makes roll visible.
    Model {
        source: "#Cube"
        x: 43
        scale: Qt.vector3d(0.2, 0.08, 0.12)
        materials: [frame]
    }
    Model {
        source: "#Cube"
        x: 96
        scale: Qt.vector3d(0.92, 0.04, 0.62)
        materials: PrincipledMaterial { baseColor: "#81a9d2"; roughness: 0.7 }
    }
    Repeater3D {
        model: 12
        delegate: Model {
            required property int index
            source: "#Cube"
            position: Qt.vector3d(63 + 22 * (index % 4), 2, 19 * (Math.floor(index / 4) - 1))
            scale: Qt.vector3d(0.205, 0.02, 0.175)
            materials: [cell]
        }
    }
    Model {
        source: "#Cube"
        position: Qt.vector3d(-12, 30, -12)
        scale: Qt.vector3d(0.21, 0.06, 0.64)
        materials: [copper]
    }
}
