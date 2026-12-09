#include "mainwindow.h"

#include <QApplication>
#include <QCoreApplication>
#include <QStyleFactory>
#include <QSurfaceFormat>

int main(int argc, char* argv[])
{
    QCoreApplication::setAttribute(Qt::AA_ShareOpenGLContexts);

    QSurfaceFormat fmt;
    fmt.setDepthBufferSize(24);
    fmt.setStencilBufferSize(8);
    fmt.setSamples(4);
    fmt.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
    QSurfaceFormat::setDefaultFormat(fmt);

    QApplication a(argc, argv);
    a.setStyle(QStyleFactory::create(QStringLiteral("Fusion")));
    MainWindow w;
    w.show();
    return QApplication::exec();
}
