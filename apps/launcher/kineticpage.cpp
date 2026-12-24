#include "kineticpage.hpp"

#include <QDesktopServices>
#include <QFile>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QUrl>
#include <QVBoxLayout>

#include <components/files/qtconversion.hpp>

namespace
{
    constexpr const char* sProjectUrl = "https://github.com/gabrielczeta-ctrl/kinetic";

    bool pathExists(const std::filesystem::path& path)
    {
        std::error_code ec;
        return std::filesystem::exists(path, ec);
    }

    // VERSION.txt: "KINETIC BETA 1.0, source commit 03626af2c1"
    QString readVersionLine(const std::filesystem::path& kineticDir)
    {
        QFile file(Files::pathToQString(kineticDir / "VERSION.txt"));
        if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
            return {};
        return QString::fromUtf8(file.readLine()).trimmed();
    }
}

QString Launcher::KineticPage::readVersion(const std::filesystem::path& kineticDir)
{
    const QString version = readVersionLine(kineticDir).section(',', 0, 0);
    return version.isEmpty() ? QStringLiteral("KINETIC") : version;
}

Launcher::KineticPage::KineticPage(const std::filesystem::path& kineticDir, QWidget* parent)
    : QWidget(parent)
    , mKineticDir(kineticDir)
{
    setObjectName("KineticPage");

    auto* title = new QLabel(readVersion(kineticDir), this);
    QFont titleFont = title->font();
    titleFont.setPointSizeF(titleFont.pointSizeF() * 1.8);
    titleFont.setBold(true);
    title->setFont(titleFont);

    const QString build = readVersionLine(kineticDir).section(',', 1).trimmed();
    auto* about = new QLabel(tr("Physical combat and locomotion for Morrowind. A modified OpenMW: "
                                "not an official OpenMW release."),
        this);
    about->setWordWrap(true);

    auto* arenaBox = new QGroupBox(tr("Duel Arena"), this);
    auto* arenaText = new QLabel(tr("Try the combat straight away: pick fighters, weapons and stages from the F8 menu. "
                                    "Your saves are not touched."),
        arenaBox);
    arenaText->setWordWrap(true);
    auto* arenaButton = new QPushButton(tr("Start the Duel Arena"), arenaBox);
    arenaButton->setEnabled(pathExists(kineticDir / "KINETIC-Arena.cmd"));
    connect(arenaButton, &QPushButton::clicked, this, &KineticPage::arenaRequested);
    auto* arenaLayout = new QHBoxLayout(arenaBox);
    arenaLayout->addWidget(arenaText, 1);
    arenaLayout->addWidget(arenaButton);

    auto* linksBox = new QGroupBox(tr("Files and Links"), this);
    auto* linksLayout = new QHBoxLayout(linksBox);
    linksLayout->addWidget(addLink(tr("Read Me"), kineticDir / "README.txt"));
    mLogButton = addLink(tr("Game Log"), kineticDir / "config" / "openmw.log");
    linksLayout->addWidget(mLogButton);
    mSavesButton = addLink(tr("Saves Folder"), kineticDir / "userdata" / "saves");
    linksLayout->addWidget(mSavesButton);
    auto* projectButton = new QPushButton(tr("Project Page"), linksBox);
    projectButton->setToolTip(sProjectUrl);
    connect(projectButton, &QPushButton::clicked, this,
        []() { QDesktopServices::openUrl(QUrl(QString::fromLatin1(sProjectUrl))); });
    linksLayout->addWidget(projectButton);

    auto* options = new QLabel(tr("KINETIC's own options are in the game: Options > Scripts > KINETIC."), this);
    options->setWordWrap(true);

    auto* layout = new QVBoxLayout(this);
    layout->addWidget(title);
    if (!build.isEmpty())
        layout->addWidget(new QLabel(build, this));
    layout->addWidget(about);
    layout->addSpacing(8);
    layout->addWidget(arenaBox);
    layout->addWidget(linksBox);
    layout->addWidget(options);
    layout->addStretch(1);
}

QPushButton* Launcher::KineticPage::addLink(const QString& text, const std::filesystem::path& path)
{
    auto* button = new QPushButton(text, this);
    button->setToolTip(Files::pathToQString(path));
    button->setEnabled(pathExists(path));
    connect(button, &QPushButton::clicked, this,
        [path]() { QDesktopServices::openUrl(QUrl::fromLocalFile(Files::pathToQString(path))); });
    return button;
}

void Launcher::KineticPage::showEvent(QShowEvent* event)
{
    // The first game writes these while the launcher may be open.
    mLogButton->setEnabled(pathExists(mKineticDir / "config" / "openmw.log"));
    mSavesButton->setEnabled(pathExists(mKineticDir / "userdata" / "saves"));
    QWidget::showEvent(event);
}
