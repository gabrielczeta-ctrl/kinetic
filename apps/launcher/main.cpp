#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <QDir>

#include <boost/program_options/options_description.hpp>
#include <boost/program_options/parsers.hpp>
#include <boost/program_options/variables_map.hpp>

#include <components/debug/debugging.hpp>
#include <components/files/configurationmanager.hpp>
#include <components/files/conversion.hpp>
#include <components/files/qtconversion.hpp>
#include <components/l10n/qttranslations.hpp>
#include <components/platform/application.hpp>
#include <components/platform/platform.hpp>

#ifdef MAC_OS_X_VERSION_MIN_REQUIRED
#undef MAC_OS_X_VERSION_MIN_REQUIRED
// We need to do this because of Qt: https://bugreports.qt-project.org/browse/QTBUG-22154
#define MAC_OS_X_VERSION_MIN_REQUIRED __ENVIRONMENT_MAC_OS_X_VERSION_MIN_REQUIRED__
#endif // MAC_OS_X_VERSION_MIN_REQUIRED

#include "maindialog.hpp"

namespace
{
    // KINETIC: the folder this launcher sits in, if it is a KINETIC package.
    // KINETIC.cmd plays with the mod list of the normal openmw.cfg but keeps
    // settings and saves in the package (config and userdata); Play has to
    // start the same game with the same saves.
    std::filesystem::path findKineticDir(const Files::ConfigurationManager& configurationManager)
    {
        std::error_code ec;
        const std::filesystem::path dir = std::filesystem::absolute(configurationManager.getLocalPath(), ec);
        if (ec || !std::filesystem::is_regular_file(dir / "data" / "kinetic.omwscripts", ec))
            return {};
        return dir;
    }

    // The configuration the game reads when started with --config=<dir>.
    void readConfigurationWith(Files::ConfigurationManager& configurationManager, const std::filesystem::path& dir)
    {
        boost::program_options::variables_map variables;
        boost::program_options::options_description description;
        Files::ConfigurationManager::addCommonOptions(description);
        const std::vector<std::string> arguments{ "--config=" + Files::pathToUnicodeString(dir) };
        boost::program_options::store(
            boost::program_options::command_line_parser(arguments).options(description).run(), variables);
        configurationManager.readConfiguration(variables, description, true);
    }
}

int runLauncher(int argc, char* argv[])
{
    Platform::init();

    boost::program_options::variables_map variables;
    boost::program_options::options_description description;
    Files::ConfigurationManager configurationManager;
    configurationManager.addCommonOptions(description);
    configurationManager.readConfiguration(variables, description, true);

    Debug::setupLogging(configurationManager.getLogPath(), "Launcher");

    try
    {
        Platform::Application app(argc, argv);

        app.setDesktopFileName("org.openmw.launcher");

        QString resourcesPath(".");
        if (!variables["resources"].empty())
        {
            resourcesPath = Files::pathToQString(variables["resources"].as<Files::MaybeQuotedPath>().u8string());
        }

        L10n::installQtTranslations(app, "launcher", resourcesPath);

        const std::filesystem::path kineticDir = findKineticDir(configurationManager);
        Files::ConfigurationManager settingsConfiguration;
        if (!kineticDir.empty())
            readConfigurationWith(settingsConfiguration, kineticDir / "config");

        Launcher::MainDialog mainWin(
            configurationManager, kineticDir.empty() ? configurationManager : settingsConfiguration, kineticDir);

        Launcher::FirstRunDialogResult result = mainWin.showFirstRunDialog();
        if (result == Launcher::FirstRunDialogResultFailure)
            return 0;

        if (result == Launcher::FirstRunDialogResultContinue)
            mainWin.show();

        int exitCode = app.exec();

        return exitCode;
    }
    catch (const std::exception& e)
    {
        Log(Debug::Error) << "Unexpected exception: " << e.what();
        return 0;
    }
}

int main(int argc, char* argv[])
{
    return Debug::wrapApplication(runLauncher, argc, argv, "Launcher");
}
