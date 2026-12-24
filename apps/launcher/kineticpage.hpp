#ifndef OPENMW_APPS_LAUNCHER_KINETICPAGE_H
#define OPENMW_APPS_LAUNCHER_KINETICPAGE_H

#include <filesystem>

#include <QString>
#include <QWidget>

class QPushButton;
class QShowEvent;

namespace Launcher
{
    /// The KINETIC page: shown only when the launcher sits in a KINETIC package.
    class KineticPage : public QWidget
    {
        Q_OBJECT

    public:
        explicit KineticPage(const std::filesystem::path& kineticDir, QWidget* parent = nullptr);

        /// "KINETIC BETA 1.0", from the package's VERSION.txt
        static QString readVersion(const std::filesystem::path& kineticDir);

    signals:
        void arenaRequested();

    protected:
        void showEvent(QShowEvent* event) override;

    private:
        QPushButton* addLink(const QString& text, const std::filesystem::path& path);

        std::filesystem::path mKineticDir;
        QPushButton* mLogButton;
        QPushButton* mSavesButton;
    };
}

#endif
