import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common

Item {

    property var model

    property int currentIndex: 0

    property int count: activePositioner.visibleChildren.length

    signal clicked()

    property int orientation: Qt.Vertical

    property int checkedDisplayMode: AbstractButton.TextUnderIcon

    property int uncheckedDisplayMode: AbstractButton.TextUnderIcon

    property list<Item> buttonItems

    property real sizeFactor: 1.0

    function setBadgeNumber(i, num) {
        // pages without a rail button (e.g. hidden ones) have no badge
        if(i >= 0 && i < buttonItems.length) {
            buttonItems[i].badgeNum = num
        }
    }

    //
    id: root

    property Item activePositioner: orientation === Qt.Vertical ? col : row

    implicitHeight: activePositioner.implicitHeight
    implicitWidth: activePositioner.implicitWidth

    property Component barButtonComponent: Component {
        Item {
            width: btn.width
            height: btn.height

            property string iconChar
            property string text
            property int index
            property alias badgeNum: btn.badgeNum
            property alias iconSource: btn.icon.source
            property alias sizeFactor: btn.sizeFactor

            NavButton {
                id: btn
                checkedDisplayMode: root.checkedDisplayMode
                uncheckedDisplayMode: root.uncheckedDisplayMode
                textFixedWidth: 50
                anchors.centerIn: parent
                iconChar: parent.iconChar
                text: parent.text
                checked: root.currentIndex === parent.index
                onClicked: {
                    root.clicked()
                    root.currentIndex = parent.index
                }
            }
        }
    }

    function construct() {

        if(model === undefined) {
            return
        }

        activePositioner.children = []

        buttonItems = []

        for(let i = 0; i < model.children.length; i++) {
            let obj = model.children[i]
            if(obj instanceof Repeater) continue
            if(!obj.show) continue
            let btn = barButtonComponent.createObject(activePositioner,
                                                      {
                                                          'text': obj.name,
                                                          'iconChar': obj.iconText,
                                                          'index': i,
                                                          'iconSource': obj.iconSource,
                                                          'sizeFactor': (obj.sizeFactor || 1.0) * root.sizeFactor,
                                                          'enabled': Qt.binding(() => { return obj.active !== false })
                                                      })
            // console.log(`created button ${btn.text} ${btn.iconChar}`)
            buttonItems.push(btn)
        }

    }

    Component.onCompleted: {
        construct()
    }

    onModelChanged: construct()

    Flickable {
        id: vScroll
        width: parent.width
        height: Math.min(contentHeight, parent.height - 100)
        anchors.centerIn: visible ? parent : undefined
        contentWidth: width
        contentHeight: col.height
        visible: root.orientation === Qt.Vertical
        clip: true

        Column {
            id: col
            width: vScroll.width
            spacing: 5
        }
    }

    MouseArea {

        z: 1

        anchors.fill: hScroll

        enabled: hScroll.visible

        acceptedButtons: Qt.NoButton

        onWheel: function(wheel) {
            hScroll.flick(wheel.angleDelta.y * 10, 0)
        }
    }

    Flickable {
        id: hScroll
        width: Math.min(contentWidth, parent.width - 40)
        height: parent.height
        anchors.centerIn: visible ? parent : undefined
        contentHeight: height
        contentWidth: row.width
        visible: root.orientation === Qt.Horizontal
        clip: true

        Row {
            id: row
            height: hScroll.height
            spacing: 5
        }
    }

}

