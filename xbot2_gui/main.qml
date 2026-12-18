import QtQuick
import QtCore
import QtQuick.Window
import QtQuick.Layouts
import QtQuick.Controls

import Common
import Menu
import Font
import Audio
import Monitoring
import Joy
import Diagnostics

ApplicationWindow {

    id: mainWindow
    width: 1280
    height: 720
    visible: true
    title: "Xbot2 Robot GUI"
    visibility: Qt.platform.os === "android" ? Window.FullScreen : Window.AutomaticVisibility

    property bool dbg: false

    // set palette
    palette {
        active {
            highlight: Material.primary
            highlightedText: Material.foreground
            buttonText: Material.foreground
            text: Material.foreground
            accent: Material.accent
            window: Material.background
        }
        inactive{
            highlight: Material.primary
            highlightedText: Material.foreground
            buttonText: Material.foreground
            text: Material.foreground
            accent: Material.accent
            window: Material.background
        }
        disabled {
            window: Qt.lighter(Material.background)
            buttonText: Material.foreground
        }
    }

    Component.onCompleted: {
        appData.keepScreenOn(true)
    }

    GamepadInterface {
        id: gamepadIfc
    }

    property alias gamepad: gamepadIfc.gamepad

    // MouseArea {
    //     z: 100
    //     height: 50
    //     width: 50
    //     anchors {
    //         left: parent.left
    //         bottom: parent.bottom
    //     }
    //     onDoubleClicked: {
    //         console.log('taking screenshot')
    //         appData.screenshot(mainWindow, `xbot2_gui_${Date()}`)
    //     }
    // }

    SoftSafetyButton {
        id: softEmergency
        client: client
        visible: CommonProperties.config.showSoftEmergency
        anchors {
            right: parent.right
            bottom: parent.bottom
            margins: 16
        }
        z: 200
        width: 70
        height: 70
        opacity: 0.8
    }

    MonWidget {
        client: client
        expanded: layout.expanded
        anchors {
            left: parent.left
            top: parent.top
            margins: 8
        }
        z: 200
        opacity: 0.8
        visible: CommonProperties.config.showMonWidget
        width: expanded ? 94 : implicitWidth
    }

    // GamepadWidget {
    //     anchors {
    //         left: parent.left
    //         bottom: parent.bottom
    //         margins: 8
    //     }
    //     z: 200
    //     opacity: 0.8
    //     visible: CommonProperties.config.showMonWidget
    //     width: expanded ? 94 : implicitWidth
    // }


    MaterialSymbols {
        id: syms
    }

    property var items: Object()

    LayoutClassHelper {
        id: layout
        targetWidth: mainWindow.width
        targetHeight: mainWindow.height
    }

    Binding {
        target: CommonProperties.geom
        property: 'compactLayout'
        value: layout.compact
    }

    // this model contains all main pages
    // (i) hello page (select server address)
    // (ii) monitoring page
    // etc

    Item {

        id: pagesModel

        PageItem {
            name: "Home"
            page: "/qt/qml/Home/HelloScreen.qml"
            iconText: MaterialSymbolNames.home
            iconFont: syms.font.family
            active: true
        }

        PageItem {
            name: "Process"
            page: "/qt/qml/Launcher/Launcher.qml"
            iconText: MaterialSymbolNames.terminal
            iconFont: syms.font.family
            active: client.isConnected || mainWindow.dbg
        }

        PageItem {
            name: "Monitoring"
            page: "/qt/qml/Monitoring/Monitoring.qml"
            iconText: MaterialSymbolNames.gauge
            iconFont: syms.font.family
            active: client.robotConnected || mainWindow.dbg
        }

        PageItem {
            name: "Diagnostics"
            page: "/qt/qml/Diagnostics/Diagnostics.qml"
            iconText: MaterialSymbolNames.ecg
            iconFont: syms.font.family
            active: true
            show: true
        }

        // PageItem {
        //     name: "Playground"
        //     page: "/qt/qml/TestThings/Playground2.qml"
        //     iconText: MaterialSymbolNames.playground
        //     iconFont: syms.font.family
        //     active: false
        //     show: false
        // }

        PageItem {
            name: "Plot"
            page: "/qt/qml/LivePlot/Plot.qml"
            iconText: MaterialSymbolNames.tableChart
            iconFont: syms.font.family
            active: client.isConnected || mainWindow.dbg
            lazyLoad: false
        }

        PageItem {
            name: "Joy"
            page: "/qt/qml/Joy/Joy.qml"
            iconText: MaterialSymbolNames.joystick
            iconFont: syms.font.family
            active: true
        }

        PageItem {
            name: "App"
            page: "/qt/qml/Main/AppLauncher.qml"
            iconText: MaterialSymbolNames.apps
            iconFont: syms.font.family
            active: true
        }
    }

    function refreshPageStack() {
        pagesStack.selectIndex(navBar.currentIndex)
    }


    NavRailWrapper {

        id: nav

        anchors {
            left: parent.left
            top: parent.top
            bottom: parent.bottom
            margins: 8
        }

        width: 80

        z: 1
        model: pagesModel

        visible: layout.expanded

        onCurrentIndexChanged: {
            navBar.currentIndex = currentIndex
            Qt.callLater(refreshPageStack)
        }

        onClicked: {
            Qt.callLater(refreshPageStack)
        }


    }


    // notifications: a bell at the bottom of the rail (or the end of the
    // bottom bar on phones) opens the panel; the badge counts unread
    // warnings and errors
    readonly property int unreadProblems: CommonProperties.notifications.unreadErrors
                                          + CommonProperties.notifications.unreadWarnings

    NavButton {
        id: bellRail
        objectName: 'notificationsButton'
        visible: layout.expanded
        iconChar: MaterialSymbolNames.notifications
        text: 'Alerts'
        Accessible.name: `Notifications, ${mainWindow.unreadProblems} unread`
        checkedDisplayMode: AbstractButton.TextUnderIcon
        uncheckedDisplayMode: AbstractButton.TextUnderIcon
        textFixedWidth: 50
        checked: notificationsPanel.opened
        badgeNum: mainWindow.unreadProblems
        z: 2
        anchors {
            horizontalCenter: nav.horizontalCenter
            bottom: parent.bottom
            bottomMargin: 16
        }
        onClicked: notificationsPanel.opened ? notificationsPanel.close() : notificationsPanel.open()
    }

    NavButton {
        id: bellBar
        objectName: 'notificationsButtonCompact'
        visible: !layout.expanded
        iconChar: MaterialSymbolNames.notifications
        text: 'Alerts'
        Accessible.name: `Notifications, ${mainWindow.unreadProblems} unread`
        sizeFactor: 1.25
        checkedDisplayMode: AbstractButton.IconOnly
        uncheckedDisplayMode: AbstractButton.IconOnly
        checked: notificationsPanel.opened
        badgeNum: mainWindow.unreadProblems
        z: 2
        anchors {
            right: parent.right
            rightMargin: CommonProperties.geom.margins
            verticalCenter: navBar.verticalCenter
        }
        onClicked: notificationsPanel.opened ? notificationsPanel.close() : notificationsPanel.open()
    }

    NotificationsPanel {
        id: notificationsPanel
        railWidth: layout.expanded ? nav.x + nav.width : 0
    }

    // badge of the page at index i of pagesModel, in the rail and the bottom bar
    // (their buttons skip hidden pages, so the button index can differ)
    function setBadge(i, num) {
        const pages = pagesModel.children
        let button = 0
        for(let k = 0; k < i && k < pages.length; k++) {
            if(pages[k] instanceof Repeater || !pages[k].show) continue
            button++
        }
        if(i < pages.length && pages[i].show) {
            nav.setBadgeNumber(button, num)
            navBar.setBadgeNumber(button, num)
        }
    }

    // the Process tab shows how many things are wrong right now
    function updateProcessBadge() {
        const pages = pagesModel.children
        for(let i = 0; i < pages.length; i++) {
            if(pages[i].name === 'Process') setBadge(i, client.system.problemCount)
        }
    }

    Connections {
        target: client.system
        function onProblemCountChanged() { mainWindow.updateProcessBadge() }
    }

    // open a page by name, and an item in it when the page can reveal one
    function navigate(pageName, target) {
        const pages = pagesModel.children
        for(let i = 0; i < pages.length; i++) {
            if(pages[i].name !== pageName) continue
            if(pages[i].active === false) return
            nav.currentIndex = i
            Qt.callLater(() => {
                const page = mainWindow.items[pageName.toLowerCase()]
                if(target && page && typeof page.reveal === 'function') page.reveal(target)
            })
            return
        }
    }

    Connections {
        target: CommonProperties.notifications
        function onPanelRequested() { notificationsPanel.open() }
        function onActionRequested(page, target) { mainWindow.navigate(page, target) }
    }

    NavRailWrapper {

        id: navBar

        visible: !layout.expanded

        model: pagesModel

        sizeFactor: 1.25

        orientation: Qt.Horizontal

        uncheckedDisplayMode: AbstractButton.IconOnly
        checkedDisplayMode: AbstractButton.TextBesideIcon

        onCurrentIndexChanged: {
            nav.currentIndex = currentIndex
            Qt.callLater(refreshPageStack)
        }

        onClicked: {
            Qt.callLater(refreshPageStack)
        }

        anchors {
            left: parent.left
            right: bellBar.left
            bottom: parent.bottom
            margins: 8
            leftMargin: CommonProperties.geom.margins
            rightMargin: 8
        }
    }

    // stack with all main pages, as defined
    // in the pagesModel element
    StackLayout {

        id: pagesStack

        function selectIndex(index) {
            if(currentIndex === index) {
                let page = itemAt(currentIndex).item
                if(page && typeof page.pageSelected === 'function') {
                    page.pageSelected()
                }
            }

            currentIndex = index

        }

        property int previousIndex: -1

        anchors {
            right: parent.right
            top: parent.top
            bottom: navBar.visible ? navBar.top : parent.bottom
            left: nav.visible ? nav.right : parent.left
            margins: 8
            leftMargin: CommonProperties.geom.margins
            rightMargin: CommonProperties.geom.margins
        }

        currentIndex: nav.currentIndex

        onCurrentIndexChanged: {

            try {
                itemAt(previousIndex).item.isCurrentPage = false
            }catch(err){}

            previousIndex = currentIndex

            try {
                itemAt(currentIndex).item.numErrors = 0
            }catch(err){}

            let page = itemAt(currentIndex).item
            if(page && typeof page.pageSelected === 'function') {
                page.pageSelected()
            }

            try {
                itemAt(currentIndex).item.isCurrentPage = true
            }catch(err){}

            mainWindow.setBadge(currentIndex, 0)
            mainWindow.updateProcessBadge()
        }

        // load all pages in the model
        Repeater {

            id: pagesStackRepeater

            function reloadAll() {
                for(let i = 0; i < count; i++) {
                    let ch = itemAt(i)
                    if(ch.active) {
                        console.log('restarted child ' + ch.pageName)
                        ch.active = false
                        ch.active = true
                    }
                }
            }

            model: pagesModel.children

            // lazy-loading of active page
            Loader {  // Item {

                Layout.fillHeight: true
                Layout.fillWidth: true

                // LoadingPage {
                //     id: loadingPage
                //     anchors.fill: parent
                //     z: 1
                // }

                // Loader {

                id: stackPageLoader
                property string pageName: ''

                // anchors.fill: parent

                // asynchronous: true
                active: pagesStack.currentIndex === index || !modelData.lazyLoad

                onStatusChanged: {
                    active = true
                }

                onLoaded: {

                    // loadingPage.opacity = 0

                    console.log(`${modelData.name} loaded`)

                    active = true

                    items[modelData.name.toLowerCase()] = item

                    // try {
                    //     item.pageSelected()
                    // }
                    // catch(err){}

                    try {
                        item.isCurrentPage = true
                    }
                    catch(err){}

                    if(item.pageName !== undefined) {
                        item.pageName = modelData.name
                    }

                    pageName = modelData.name

                }

                Component.onCompleted: {
                    // this is the "constructor"
                    // each page has a .client elem
                    setSource(modelData.page, {'client': client})
                }

                Connections {
                    target: stackPageLoader.item
                    ignoreUnknownSignals: true

                    function onRestartUi() {
                        console.log('onRestartUi: calling pagesStackRepeater.reloadAll()')
                        pagesStackRepeater.reloadAll()
                    }

                    function onNumErrorsChanged() {
                        // the Process badge counts current problems instead
                        if(modelData.name === 'Process') {
                            return
                        }
                        if(index !== pagesStack.currentIndex) {
                            mainWindow.setBadge(index, stackPageLoader.item.numErrors)
                        }
                        else {
                            item.numErrors = 0
                        }
                    }
                }
            }

            // }
        }
    }

    // Rectangle {
    //     color: 'red'
    //     width: 300
    //     height: 200
    //     x: parent.width - width - 20
    //     y: parent.height - height - 20
    //     z: 10
    //     MouseArea {
    //         anchors.fill: parent
    //         drag.target: parent
    //         drag.smoothed: true
    //     }
    // }


    NotificationPopup {

        id: notificationPopup
        objectName: 'notificationPopup'
        property bool showPopup: false

        width: layout.compact ? pagesStack.width : 600
        height: Math.min(implicitHeight, mainWindow.height/2)

        anchors.horizontalCenter: parent.horizontalCenter
        y: showPopup ? mainWindow.height - height - 24 : mainWindow.height

        Behavior on y {
            SequentialAnimation {
                NumberAnimation {
                    easing.type: Easing.OutQuad
                }
                ScriptAction {
                    script: {
                        if(!notificationPopup.showPopup) {
                            notificationPopup.clear()
                        }
                    }
                }
            }
        }

        // an error stays until dismissed, warnings hide after a while
        property bool hasError: false

        Timer {
            id: hideTimer
            interval: 5000
            onTriggered: {
                if(!notificationPopup.hasError) notificationPopup.showPopup = false
            }
        }


        onDismissRequested: {
            showPopup = false
            hasError = false
        }

        onShowPopupChanged: {
            if(!showPopup) hasError = false
        }

        // turned off while one is shown: it goes away
        Connections {
            target: CommonProperties.config
            function onShowNotificationPopupsChanged() {
                if(!CommonProperties.config.showNotificationPopups) notificationPopup.showPopup = false
            }
        }

        Connections {
            target: CommonProperties.notifications

            function onNewWarning(txt, name) {
                if(notificationsPanel.opened || !CommonProperties.config.showNotificationPopups) return
                notificationPopup.addMsg(txt, name, 1)
                notificationPopup.showPopup = true
                hideTimer.restart()
            }

            function onNewError(txt, name) {
                if(notificationsPanel.opened || !CommonProperties.config.showNotificationPopups) return
                notificationPopup.addMsg(txt, name, 2)
                notificationPopup.hasError = true
                notificationPopup.showPopup = true
                hideTimer.restart()
            }
        }

    }

    // the object handling communication with the backend (server)
    ClientEndpoint {
        id: client

        onConnected: {
            nav.construct()
            navBar.construct()
            Qt.callLater(mainWindow.updateProcessBadge)
        }
    }


    // audio
    Connections {

        target: AudioBroadcaster

        function onReadyRead() {

            if(AudioBroadcaster.bytesAvailable < 2048 ||
                    !AudioBroadcaster.enableSend)
            {
                return
            }

            let data = AudioBroadcaster.readBase64(2048)

            let msg = {
                'type': 'speech',
                'data': data
            }

            client.sendTextMessage(JSON.stringify(msg))
        }
    }

    // joy based navigation
    Connections {

        target: gamepad

        function onButtonL1Changed(value) {
            if(value) {
                // decrement and wrap
                navBar.currentIndex = (navBar.currentIndex - 1 + pagesModel.children.length) %
                        pagesModel.children.length
            }
        }

        function onButtonR1Changed(value) {
            if(value) {
                // increment and wrap
                navBar.currentIndex = (navBar.currentIndex + 1 +pagesModel.children.length) %
                        pagesModel.children.length
            }
        }

        function onButtonStartChanged(value) {
            if(value) {
                let page = pagesStack.itemAt(pagesStack.currentIndex).item
                page.toggleAcquireGamepad()
            }
        }
    }

    Settings {
        category: 'layout'
        property alias x: mainWindow.x
        property alias y: mainWindow.y
        property alias width: mainWindow.width
        property alias height: mainWindow.height
        property alias orientationBasedLayout: layout.orientationBasedLayout
    }

}
