import QtQuick
import QtQuick3D
import QtQuick3D.Helpers

import RobotModel
import Common
import Main
import "RobotModelNode.js" as Logic

Node {

    property ClientEndpoint client

    property real alpha: 1.0

    property color color: 'red'

    // use the urdf material colors where defined, 'color' elsewhere
    property bool useUrdfColors: false

    property string referenceLink

    property alias jointNames: robotModel.jointNames

    property alias ndof: robotModel.ndof

    property bool axesVisible: false

    property var q: Array(ndof).fill(0.0)

    property list<string> selectedJoints

    // the joints the GUI knows (joint states): a link selects the closest
    // movable joint above it that is one of these, and all the links that
    // select the same joint highlight together; empty: the closest movable
    property var guiJointNames: []

    function selectableJoint(linkName) {
        const joints = robotModel.movableAncestorJoints(linkName)
        if(guiJointNames.length === 0) return joints[0] ?? ''
        return joints.find(j => guiJointNames.indexOf(j) >= 0) ?? ''
    }

    signal modelChanged()

    onQChanged: updateQ(q)
    onReferenceLinkChanged: {
        if(visualRepeater.count > 0) {
            updateQ(q)
        }
    }

    function updateQ(q) {
        Logic.updateQ(q)
    }

    function updateTf() {
        Logic.updateTf()
    }

    function createViewer() {
        Logic.createViewer()
        // Logic.updateTf()
    }


    // private
    id: root

    Repeater3D {

        id: visualRepeater

        model: 0

        delegate: CustomMesh {
//            name: modelData.linkName
//            type: modelData.type
            meshUri: modelData.filename
            parentJointName: root.selectableJoint(modelData.linkName)
            cylinderLength: modelData.length || 0
            cylinderRadius: modelData.radius || 0
            scale: modelData.scale
            localPosition: modelData.origin_xyz
            localRotation: modelData.origin_rot
            color: root.useUrdfColors && modelData.urdfColor ? modelData.urdfColor : root.color
            alpha: root.alpha
            visible: root.visible
            client: root.client
            axesVisible: root.axesVisible
            isSelected: root.selectedJoints.indexOf(parentJointName) >= 0
        }
    }

    RobotModel {
        id: robotModel
        onModelChanged: root.modelChanged()
    }

    Component.onCompleted: {
        createViewer()
    }
}
