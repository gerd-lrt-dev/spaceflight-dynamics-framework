pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import QtQuick3D

Rectangle {
    id: scene
    color: "#101923"

    // SDF active body-to-inertial rotations, in scalar-first order.
    readonly property real h: Math.SQRT1_2
    readonly property list<quaternion> orientations: [
        Qt.quaternion(1, 0, 0, 0),
        Qt.quaternion(h, h, 0, 0), Qt.quaternion(h, -h, 0, 0),
        Qt.quaternion(h, 0, h, 0), Qt.quaternion(h, 0, -h, 0),
        Qt.quaternion(h, 0, 0, h), Qt.quaternion(h, 0, 0, -h)
    ]
    property int preset: 0
    readonly property quaternion attitude: orientations[preset]
    readonly property alias body: vehicle

    // Apply the same change of basis to body and world: (x, y, z) -> (y, -z, -x).
    // For a proper rotation only the quaternion's vector part changes basis.
    function toRenderer(q: quaternion): quaternion {
        return Qt.quaternion(q.scalar, q.y, -q.z, -q.x)
    }

    View3D {
        id: view
        anchors.left: parent.left
        anchors.right: panel.left
        anchors.top: parent.top
        anchors.bottom: parent.bottom
        camera: fixedCamera

        environment: SceneEnvironment {
            antialiasingMode: SceneEnvironment.MSAA
            antialiasingQuality: SceneEnvironment.High
        }
        OrthographicCamera {
            id: fixedCamera
            position: Qt.vector3d(-725, 555, 575)
            lookAtNode: origin
            horizontalMagnification: Math.max(1, Math.min(view.width, view.height)) / 492
            verticalMagnification: horizontalMagnification
        }
        DirectionalLight {
            rotation: Qt.quaternion(0.85, -0.45, -0.25, -0.15).normalized()
            ambientColor: "#788595"
            brightness: 0.95
        }
        DirectionalLight {
            rotation: Qt.quaternion(0.32, -0.14, 0.9, 0.25).normalized()
            brightness: 0.48
        }

        Node {
            id: origin
            ReferenceAxis {
                viewer: fixedCamera
                label: "+X"
                tint: "#ff847f"
                rotation: Qt.quaternion(scene.h, -scene.h, 0, 0)
            }
            ReferenceAxis {
                viewer: fixedCamera
                label: "+Y"
                tint: "#71dfb0"
                rotation: Qt.quaternion(scene.h, 0, 0, -scene.h)
            }
            ReferenceAxis {
                viewer: fixedCamera
                label: "+Z"
                tint: "#76b6ff"
                rotation: Qt.quaternion(0, 1, 0, 0)
            }
            TestBody {
                id: vehicle
                rotation: scene.toRenderer(scene.attitude)
            }
        }
    }

    Column {
        x: 28
        y: 25
        spacing: 6
        Text {
            text: "Spacecraft attitude"
            color: "#f4f7fa"
            font.pixelSize: 24
            font.weight: Font.DemiBold
        }
        Text {
            text: "Fixed MCI axes  /  SBF body"
            font.pixelSize: 14
            color: "#9fb1c4"
        }
    }

    Row {
        x: 28
        anchors.bottom: parent.bottom
        anchors.bottomMargin: 24
        spacing: 26
        Repeater {
            model: ["Nose  SBF +X", "Panel  SBF +Y"]
            delegate: Row {
                id: marker
                required property int index
                required property string modelData
                spacing: 8
                Rectangle {
                    width: 10
                    height: 10
                    radius: 2
                    anchors.verticalCenter: parent.verticalCenter
                    color: marker.index === 0 ? "#ff9b48" : "#549aff"
                }
                Text { text: marker.modelData; color: "#c8d5e1"; font.pixelSize: 14 }
            }
        }
    }

    component Choice: Button {
        id: control
        required property int choice
        objectName: "preset" + choice
        checked: scene.preset === choice
        onClicked: scene.preset = choice
        Layout.fillWidth: true
        implicitHeight: 40
        contentItem: Text {
            text: control.text
            color: control.checked ? "#11242a" : "#e3ebf4"
            font.pixelSize: 15
            font.weight: Font.DemiBold
            horizontalAlignment: Text.AlignHCenter
            verticalAlignment: Text.AlignVCenter
        }
        background: Rectangle {
            radius: 6
            color: control.checked ? "#8de3d4" : control.hovered ? "#324357" : "#243346"
            border.width: control.visualFocus ? 2 : 0
            border.color: "white"
        }
    }

    Rectangle {
        id: panel
        color: "#182330"
        width: 300
        anchors.right: parent.right
        anchors.top: parent.top
        anchors.bottom: parent.bottom

        ColumnLayout {
            anchors.fill: parent
            anchors.margins: 26
            spacing: 12
            Text {
                text: "Orientation"
                color: "#f4f7fa"
                font.pixelSize: 20
                font.weight: Font.DemiBold
            }
            Text {
                text: "Quarter turns from identity"
                color: "#a5b9cd"
                font.pixelSize: 14
                Layout.bottomMargin: 10
            }
            Choice { text: "Identity"; choice: 0 }
            Repeater {
                model: ["X   Roll", "Y   Pitch", "Z   Yaw"]
                delegate: RowLayout {
                    id: axisRow
                    required property int index
                    required property string modelData
                    spacing: 8
                    Text {
                        text: axisRow.modelData
                        Layout.preferredWidth: 76
                        font.pixelSize: 15
                        color: "#dce6f0"
                    }
                    Choice {
                        text: "+90°"
                        choice: 2 * axisRow.index + 1
                        Accessible.name: axisRow.modelData + " plus 90 degrees"
                    }
                    Choice {
                        text: "−90°"
                        choice: 2 * axisRow.index + 2
                        Accessible.name: axisRow.modelData + " minus 90 degrees"
                    }
                }
            }
            Item { Layout.fillHeight: true }
            Rectangle { color: "#354456"; implicitHeight: 1; Layout.fillWidth: true }
            Text {
                text: "SBF → MCI quaternion"
                font.pixelSize: 15
                font.weight: Font.DemiBold
                color: "#f4f7fa"
                Layout.topMargin: 8
            }
            Repeater {
                model: [scene.attitude.scalar, scene.attitude.x, scene.attitude.y, scene.attitude.z]
                delegate: RowLayout {
                    id: valueRow
                    required property int index
                    required property real modelData
                    Text {
                        text: "wxyz"[valueRow.index]
                        color: "#a5b9cd"
                        font.pixelSize: 16
                        Layout.fillWidth: true
                    }
                    Text {
                        text: valueRow.modelData.toFixed(6)
                        font.pixelSize: 16
                        font.features: { "tnum": 1 }
                        color: "#dce6f0"
                    }
                }
            }
        }
    }
}
