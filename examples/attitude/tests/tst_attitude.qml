import QtQuick
import QtTest
import ".."

Item {
    width: 1000
    height: 640

    AttitudeScene { id: scene; anchors.fill: parent }

    TestCase {
        name: "Attitude"
        when: windowShown

        // Fixed MCI directions expressed in Qt scene coordinates.
        readonly property vector3d xAxis: Qt.vector3d(0, 0, -1)
        readonly property vector3d yAxis: Qt.vector3d(1, 0, 0)
        readonly property vector3d zAxis: Qt.vector3d(0, -1, 0)

        function test_orientation_data() {
            return [
                { tag: "identity", index: 0, nose: xAxis, panel: yAxis },
                { tag: "+X", index: 1, nose: xAxis, panel: zAxis },
                { tag: "-X", index: 2, nose: xAxis, panel: zAxis.times(-1) },
                { tag: "+Y", index: 3, nose: zAxis.times(-1), panel: yAxis },
                { tag: "-Y", index: 4, nose: zAxis, panel: yAxis },
                { tag: "+Z", index: 5, nose: yAxis, panel: xAxis.times(-1) },
                { tag: "-Z", index: 6, nose: yAxis.times(-1), panel: xAxis }
            ]
        }

        function test_orientation(data) {
            scene.preset = (data.index + 1) % scene.orientations.length
            const button = findChild(scene, "preset" + data.index)
            verify(button !== null)
            verify(!button.checked)
            mouseClick(button)
            compare(scene.preset, data.index)
            verify(button.checked)
            mouseClick(button)
            verify(button.checked)
            verify(scene.body.mapDirectionToScene(xAxis).fuzzyEquals(data.nose, 1e-5))
            verify(scene.body.mapDirectionToScene(yAxis).fuzzyEquals(data.panel, 1e-5))
        }
    }
}
