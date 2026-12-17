#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QtQuickControls2/QQuickStyle>
#include <QFont>
#include <QCommandLineParser>
#include <QtWidgets/QApplication>
#include <QtQml/qqmlregistration.h>
#include <QtQuickWidgets/QtQuickWidgets>
#include <QCryptographicHash>
#include <QLoggingCategory>
#include <cstring>

#include "RobotModel/robot_model.h"
#include "testdriver.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/val.h>
#endif

#ifndef __EMSCRIPTEN__
#include <QtWebView/QtWebView>
#include "ViewerQuick3D/meshgeometry.h"
#endif

#include <QtCore/qcoreapplication_platform.h>

class AppData : public QObject
{
    Q_OBJECT

public:

    AppData(QObject * parent = nullptr):
        QObject(parent)
    {
        version = {XBOT2_GUI_VERSION_MAJOR, XBOT2_GUI_VERSION_MINOR, XBOT2_GUI_VERSION_PATCH};
        versionString = QString("%1.%2.%3").arg(version[0]).arg(version[1]).arg(version[2]);
#ifdef __EMSCRIPTEN__
        wasm = true;
#endif
#ifdef XBOT2_GUI_USE_GAMEPAD
        hasGamepadCapability = true;
#endif
    }

    // all set before the QML is loaded: constant for QML bindings
    Q_PROPERTY(QList<int> version MEMBER version CONSTANT);

    Q_PROPERTY(QString hostname MEMBER hostname CONSTANT);

    Q_PROPERTY(bool hasGamepadCapability MEMBER hasGamepadCapability CONSTANT);

    Q_PROPERTY(int port MEMBER port CONSTANT);

    Q_PROPERTY(bool wasm MEMBER wasm CONSTANT);

    Q_PROPERTY(bool portFromCmdLine MEMBER portFromCmdLine CONSTANT);

    Q_INVOKABLE void updateUi();

    Q_INVOKABLE uint64_t getTimeNs() const;

    Q_INVOKABLE QString getDateTime() const;

    Q_INVOKABLE QString cryptoHash(QString text) const
    {
        QCryptographicHash hasher(QCryptographicHash::Algorithm::Sha256);
        hasher.addData(text.toUtf8());
        return QString(hasher.result().toBase64());
    }

    Q_INVOKABLE bool copyToClipboard(QString text)
    {
        auto clipboard = QGuiApplication::clipboard();

        if(!clipboard)
        {
            qWarning("could not get clipboard");
            return false;
        }

        clipboard->setText(text);
        return true;
    }

    Q_INVOKABLE QByteArray base64ToBytes(QString b64)
    {
        return QByteArray::fromBase64(b64.toUtf8());
    }

    Q_INVOKABLE static QUrl fromUserInput(const QString& userInput)
    {
        if (userInput.isEmpty())
            return QUrl::fromUserInput("about:blank");
        const QUrl result = QUrl::fromUserInput(userInput);
        return result.isValid() ? result : QUrl::fromUserInput("about:blank");
    }

    Q_INVOKABLE void screenshot(QQuickWindow *widget, QString fileName)
    {
        QPixmap pixmap = QPixmap::fromImage(widget->grabWindow());
        QFile f(fileName.replace(" ", "_") + ".png");
        f.open(QIODevice::WriteOnly);
        if(f.isOpen()) {
            pixmap.save(&f, "PNG");
        }
    }

    Q_INVOKABLE void keepScreenOn(bool on)
    {
#ifdef ANDROID
        QNativeInterface::QAndroidApplication::runOnAndroidMainThread(
            [on]()
            {
                QJniObject activity = QNativeInterface::QAndroidApplication::context();

                if (activity.isValid())
                {
                    QJniObject window =
                        activity.callObjectMethod("getWindow", "()Landroid/view/Window;");

                    if (window.isValid())
                    {
                        const int FLAG_KEEP_SCREEN_ON = 128;

                        if (on)
                        {
                            window.callMethod<void>("addFlags", "(I)V", FLAG_KEEP_SCREEN_ON);
                        }
                        else
                        {
                            window.callMethod<void>("clearFlags", "(I)V", FLAG_KEEP_SCREEN_ON);
                        }
                    }
                }

                QJniEnvironment env;

                if (env->ExceptionCheck()) {
                    env->ExceptionClear();
                }
            });
#else
        static_cast<void>(on);
#endif
    }

public:

    QString hostname { "localhost" };
    int port { 8080 };
    QList<int> version;
    QString versionString;
    bool wasm = false;
    bool portFromCmdLine = false;
    bool hasGamepadCapability = false;


};

// Console output: warnings and errors only, unless --verbose is given or
// QT_LOGGING_RULES is set. QML console.log is debug and console.info is
// info, like qDebug and qInfo, so they are hidden too.
static void setupLogging(int argc, char *argv[])
{
    bool verbose = false;
    for(int i = 1; i < argc; i++)
    {
        verbose = verbose || std::strcmp(argv[i], "--verbose") == 0;
    }

    if(verbose || !qEnvironmentVariableIsEmpty("QT_LOGGING_RULES"))
    {
        return;
    }

    QLoggingCategory::setFilterRules(QStringLiteral("*.debug=false\n*.info=false"));

    // The evdev gamepad plugin warns, in the default category shared with our
    // own warnings, once per /dev/input device it cannot open: every device
    // for a normal user. Drop only those lines.
    static QtMessageHandler qtHandler = nullptr;
    qtHandler = qInstallMessageHandler([](QtMsgType type, const QMessageLogContext &ctx, const QString &msg)
    {
        if(type == QtWarningMsg && msg.startsWith(QLatin1String("Device discovery cannot open device")))
        {
            return;
        }
        qtHandler(type, ctx, msg);
    });
}

int main(int argc, char *argv[])
{
    // before QApplication, so that plugins loaded with it are filtered too
    setupLogging(argc, argv);

#if defined(Q_OS_LINUX) && !defined(Q_OS_ANDROID)
    // Qt Multimedia 6.11's PipeWire device monitor sometimes crashes inside
    // libpipewire while it starts (about 1 start in 40 on an Ubuntu 24.04
    // desktop): list audio devices through PulseAudio instead, which
    // PipeWire also serves. QT_AUDIO_BACKEND=pipewire brings it back.
    if(!qEnvironmentVariableIsSet("QT_AUDIO_BACKEND"))
    {
        qputenv("QT_AUDIO_BACKEND", "pulseaudio");
    }
#endif

    // create appdata global object
    AppData appdata;

#ifdef __EMSCRIPTEN__
    emscripten::val location = emscripten::val::global("location");
    appdata.hostname = QString::fromStdString(location["hostname"].as<std::string>());
    appdata.port = std::stoi(location["port"].as<std::string>());
#endif

#ifndef __EMSCRIPTEN__
    // Qt WebView requires initialization before constructing QApplication.
    QtWebView::initialize();
#endif

    // set app properties
    QApplication app(argc, argv);
    auto font = app.font();
    qInfo() << "FONT" <<  font;
    font.setPixelSize(12);
    app.setFont(font);

    app.setOrganizationName("iit-hhcm");
    app.setOrganizationDomain("hhcm.iit");
    app.setApplicationName("XBot2 UI");
    app.setApplicationVersion(appdata.versionString);


    // cli
    QCommandLineParser parser;
    parser.addHelpOption();
    parser.addVersionOption();

    parser.addOptions({
                       {{"p", "port"}, "Server port", "port"},
                       // read by setupLogging() before the parser exists
                       {"verbose", "Print debug and info messages, not only warnings and errors"},
                       // automated GUI tests, see testdriver.h
                       {"test", "Run a GUI test script and exit", "script.qml"}
    });

    parser.process(app);

    if(parser.isSet("port"))
    {
        appdata.port = parser.value("port").toInt();
        appdata.portFromCmdLine = true;
        qInfo() << "set port to " << appdata.port;
    }

    // setup environment

    // verbose output
    //    qputenv("QSG_INFO", "1");
    QQuickStyle::setStyle("Material");
    qputenv("QT_QUICK_CONTROLS_MATERIAL_THEME", "Dark");
    qputenv("QT_QUICK_CONTROLS_MATERIAL_VARIANT", "Dense");
    qputenv("QT3D_RENDERER", "opengl");
    qputenv("QT_FFMPEG_RTSP_TRANSPORT", "udp");

    // //list all qrc files
    // QDirIterator it(":", QDirIterator::Subdirectories);
    // while (it.hasNext()) {
    //     qDebug() << it.next();
    //     auto info = it.fileInfo();
    //     if(info.baseName() == "qmldir")
    //     {
    //         QFile f(info.absolutePath());
    //         f.open(QIODeviceBase::ReadOnly);
    //         qDebug() << "qmldir content" << f.readAll().toStdString();
    //     }
    // }


    // register appdata
    QQmlApplicationEngine engine;
    engine.rootContext()->setContextProperty("appData", &appdata);

    // // Get current paths
    // QStringList paths = engine.importPathList();

    // // Make sure qrc:/qt/qml is first
    // paths.removeAll(QStringLiteral("qrc:/qt/qml"));
    // paths.prepend(QStringLiteral("qrc:/qt/qml"));

    // engine.setImportPathList(paths);

    // load main qml file
    const QUrl url(QStringLiteral("qrc:/qt/qml/Main/main.qml"));
    QObject::connect(&engine, &QQmlApplicationEngine::objectCreated,
                     &app, [url](QObject *obj, const QUrl &objUrl) {
        if (!obj && url == objUrl)
            QCoreApplication::exit(-1);
    }, Qt::QueuedConnection);
    engine.load(url);

    // automated GUI test
    if(parser.isSet("test") && !engine.rootObjects().isEmpty())
    {
        auto *window = qobject_cast<QQuickWindow *>(engine.rootObjects().constFirst());
        auto *driver = new TestDriver(&engine, parser.value("test"), &app);
        driver->start(window);
    }

    // run event loop
    return app.exec();
}

#include "main.moc"

void AppData::updateUi()
{
    QCoreApplication::processEvents();
}

uint64_t AppData::getTimeNs() const
{
    auto now = std::chrono::high_resolution_clock::now();
    return now.time_since_epoch().count();
}

QString AppData::getDateTime() const
{
    return QDateTime::currentDateTime().toString("yyyy_MM_dd_hh_mm_ss");
}
