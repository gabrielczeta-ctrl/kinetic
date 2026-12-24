#include <components/debug/debugging.hpp>
#include <components/fallback/fallback.hpp>
#include <components/fallback/validate.hpp>
#include <components/files/configurationmanager.hpp>
#include <components/misc/osgpluginchecker.hpp>
#include <components/misc/rng.hpp>
#include <components/platform/platform.hpp>
#include <components/version/version.hpp>

#include "mwgui/debugwindow.hpp"

#include "engine.hpp"
#include "mwlua/kineticbindings.hpp"
#include "mwphysics/physicssystem.hpp"
#include "options.hpp"

#include <boost/program_options/variables_map.hpp>

#if defined(_WIN32)
#include <components/misc/windows.hpp>
// makes __argc and __argv available on windows
#include <cstdlib>

extern "C" __declspec(dllexport) DWORD AmdPowerXpressRequestHighPerformance = 0x00000001;
#endif

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <string_view>

#if (defined(__APPLE__) || defined(__linux) || defined(__unix) || defined(__posix))
#include <unistd.h>
#endif

/**
 * \brief Parses application command line and calls \ref Cfg::ConfigurationManager
 * to parse configuration files.
 *
 * Results are directly written to \ref Engine class.
 *
 * \retval true - Everything goes OK
 * \retval false - Error
 */
bool parseOptions(int argc, char** argv, OMW::Engine& engine, Files::ConfigurationManager& cfgMgr)
{
    // Create a local alias for brevity
    namespace bpo = boost::program_options;
    typedef std::vector<std::string> StringsVector;

    bpo::options_description desc = OpenMW::makeOptionsDescription();
    bpo::variables_map variables;

    Files::parseArgs(argc, argv, variables, desc);
    bpo::notify(variables);

    if (variables.count("help"))
    {
        Debug::getRawStdout() << desc << std::endl;
        return false;
    }

    if (variables.count("version"))
    {
        Debug::getRawStdout() << Version::getOpenmwVersionDescription() << std::endl;
        return false;
    }

    cfgMgr.processPaths(variables, std::filesystem::current_path());

    cfgMgr.readConfiguration(variables, desc);

    Debug::setupLogging(cfgMgr.getLogPath(), "OpenMW");
    Log(Debug::Info) << Version::getOpenmwVersionDescription();

    Settings::Manager::load(cfgMgr);

    MWGui::DebugWindow::startLogRecording();

    engine.setGrabMouse(!variables["no-grab"].as<bool>());

    // Font encoding settings
    std::string encoding(variables["encoding"].as<std::string>());
    Log(Debug::Info) << ToUTF8::encodingUsingMessage(encoding);
    engine.setEncoding(ToUTF8::calculateEncoding(encoding));

    Files::PathContainer dataDirs(asPathContainer(variables["data"].as<Files::MaybeQuotedPathContainer>()));

    Files::PathContainer::value_type local(variables["data-local"]
                                               .as<Files::MaybeQuotedPathContainer::value_type>()
                                               .u8string()); // This call to u8string is redundant, but required to
                                                             // build on MSVC 14.26 due to implementation bugs.
    if (!local.empty())
        dataDirs.push_back(std::move(local));

    StringsVector content = variables["content"].as<StringsVector>();
    if (content.empty())
    {
        Log(Debug::Error) << "No content file given (esm/esp, nor omwgame/omwaddon). Aborting...";
        return false;
    }
    engine.addContentFile("builtin.omwscripts");
    std::set<std::string> contentDedupe{ "builtin.omwscripts" };
    for (const auto& contentFile : content)
    {
        if (!contentDedupe.insert(contentFile).second)
        {
            Log(Debug::Error) << "Content file specified more than once: " << contentFile << ". Aborting...";
            return false;
        }
    }

    // Auto-mount KINETIC's bundled scripts and optional Duel Arena add-on beside
    // openmw.exe so launching openmw.exe directly (Explorer, OpenMW Launcher,
    // MO2, MOMW/umo, Portmod) loads user mods identically to normal OpenMW
    // while keeping KINETIC active automatically.
    {
        const auto envFlagTrue = [](const char* name) {
            const char* val = std::getenv(name);
            return val != nullptr && *val != '\0' && std::atoi(val) != 0;
        };
        const auto asciiCiEqual = [](std::string_view a, std::string_view b) {
            if (a.size() != b.size())
                return false;
            for (std::size_t i = 0; i < a.size(); ++i)
                if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i])))
                    return false;
            return true;
        };
        const auto hasContent = [&](std::string_view name) {
            return std::any_of(content.begin(), content.end(),
                [&](const std::string& entry) { return asciiCiEqual(entry, name); });
        };
        const auto hasDataDir = [&](const std::filesystem::path& candidate) {
            std::error_code ec;
            for (const auto& dir : dataDirs)
            {
                if (std::filesystem::equivalent(dir, candidate, ec) && !ec)
                    return true;
                ec.clear();
            }
            return false;
        };
        // Insert KINETIC's bundled data right after resources/vfs-mw (if present)
        // so user mods and data-local keep normal OpenMW override priority.
        // Fall back to appending (never index 0 ahead of resources/vfs) if vfs-mw is absent.
        std::size_t kineticInsertPos = dataDirs.size();
        for (std::size_t i = 0; i < dataDirs.size(); ++i)
        {
            const std::u8string leaf = dataDirs[i].filename().u8string();
            const std::string_view leafView(reinterpret_cast<const char*>(leaf.data()), leaf.size());
            if (asciiCiEqual(leafView, "vfs-mw"))
            {
                kineticInsertPos = i + 1;
                break;
            }
        }
        const auto insertKineticDir = [&](const std::filesystem::path& dir) {
            if (hasDataDir(dir))
                return;
            dataDirs.insert(dataDirs.begin() + static_cast<std::ptrdiff_t>(kineticInsertPos), dir);
            ++kineticInsertPos;
        };

        const std::filesystem::path localDir = cfgMgr.getLocalPath();
        std::error_code ec;
        if (!envFlagTrue("OPENMW_KINETIC_NO_AUTO_SCRIPTS"))
        {
            const std::filesystem::path kineticDataDir = localDir / "data";
            if (std::filesystem::is_regular_file(kineticDataDir / "kinetic.omwscripts", ec))
            {
                insertKineticDir(kineticDataDir);
                if (!hasContent("kinetic.omwscripts"))
                {
                    content.emplace_back("kinetic.omwscripts");
                    Log(Debug::Info) << "KINETIC: auto-loaded kinetic.omwscripts from " << kineticDataDir;
                }
            }
            ec.clear();

            // Keep data-arena/ opt-in (loaded by KINETIC-Arena*.cmd or explicit
            // OPENMW_KINETIC_AUTO_ARENA=1 / --content=ragdoll_test_area.omwaddon)
            // so normal playthrough saves never bake ragdoll_test_area.omwaddon into
            // their master list.
            const bool wantAutoArena
                = (envFlagTrue("OPENMW_KINETIC_AUTO_ARENA") || hasContent("ragdoll_test_area.omwaddon"))
                && !envFlagTrue("OPENMW_KINETIC_NO_AUTO_ARENA");
            if (wantAutoArena && hasContent("Morrowind.esm"))
            {
                const std::filesystem::path arenaDataDir = localDir / "data-arena";
                if (std::filesystem::is_regular_file(arenaDataDir / "kinetic_arena.omwscripts", ec))
                {
                    insertKineticDir(arenaDataDir);
                    bool addedArena = false;
                    ec.clear();
                    if (std::filesystem::is_regular_file(arenaDataDir / "ragdoll_test_area.omwaddon", ec)
                        && !hasContent("ragdoll_test_area.omwaddon"))
                    {
                        content.emplace_back("ragdoll_test_area.omwaddon");
                        addedArena = true;
                    }
                    if (!hasContent("kinetic_arena.omwscripts"))
                    {
                        content.emplace_back("kinetic_arena.omwscripts");
                        addedArena = true;
                    }
                    if (addedArena)
                        Log(Debug::Info) << "KINETIC: loaded Duel Arena from " << arenaDataDir;
                }
            }
        }
    }

    cfgMgr.filterOutNonExistingPaths(dataDirs);

    engine.setResourceDir(variables["resources"]
                              .as<Files::MaybeQuotedPath>()
                              .u8string()); // This call to u8string is redundant, but required to build on MSVC 14.26
                                            // due to implementation bugs.
    engine.setDataDirs(dataDirs);

    // fallback archives
    StringsVector archives = variables["fallback-archive"].as<StringsVector>();
    for (StringsVector::const_iterator it = archives.begin(); it != archives.end(); ++it)
    {
        engine.addArchive(*it);
    }

    for (auto& file : content)
    {
        engine.addContentFile(file);
    }

    StringsVector groundcover = variables["groundcover"].as<StringsVector>();
    for (auto& file : groundcover)
    {
        engine.addGroundcoverFile(file);
    }

    if (variables.count("lua-scripts"))
    {
        Log(Debug::Warning) << "Lua scripts have been specified via the old lua-scripts option and will not be loaded. "
                               "Please update them to a version which uses the new omwscripts format.";
    }

    // startup-settings
    engine.setCell(variables["start"].as<std::string>());
    engine.setSkipMenu(variables["skip-menu"].as<bool>(), variables["new-game"].as<bool>());
    if (!variables["skip-menu"].as<bool>() && variables["new-game"].as<bool>())
        Log(Debug::Warning) << "Warning: new-game used without skip-menu -> ignoring it";

    // scripts
    engine.setCompileAll(variables["script-all"].as<bool>());
    engine.setCompileAllDialogue(variables["script-all-dialogue"].as<bool>());
    engine.setScriptConsoleMode(variables["script-console"].as<bool>());
    engine.setStartupScript(variables["script-run"].as<std::string>());
    engine.setWarningsMode(variables["script-warn"].as<int>());
    engine.setSaveGameFile(variables["load-savegame"].as<Files::MaybeQuotedPath>().u8string());

    // other settings
    Fallback::Map::init(variables["fallback"].as<Fallback::FallbackMap>().mMap);
    engine.setSoundUsage(!variables["no-sound"].as<bool>());
    engine.setActivationDistanceOverride(variables["activate-dist"].as<int>());
    engine.enableFontExport(variables["export-fonts"].as<bool>());
    engine.setRandomSeed(variables["random-seed"].as<unsigned int>());

    return true;
}

namespace
{
    class OSGLogHandler : public osg::NotifyHandler
    {
        void notify(osg::NotifySeverity severity, const char* msg) override
        {
            // Copy, because osg logging is not thread safe.
            std::string msgCopy(msg);
            if (msgCopy.empty())
                return;

            Debug::Level level;
            switch (severity)
            {
                case osg::ALWAYS:
                case osg::FATAL:
                    level = Debug::Error;
                    break;
                case osg::WARN:
                case osg::NOTICE:
                    level = Debug::Warning;
                    break;
                case osg::INFO:
                    level = Debug::Info;
                    break;
                case osg::DEBUG_INFO:
                case osg::DEBUG_FP:
                default:
                    level = Debug::Debug;
            }
            std::string_view s(msgCopy);
            if (s.size() < 1024)
                Log(level) << (s.back() == '\n' ? s.substr(0, s.size() - 1) : s);
            else
            {
                while (!s.empty())
                {
                    size_t lineSize = 1;
                    while (lineSize < s.size() && s[lineSize - 1] != '\n')
                        lineSize++;
                    Log(level) << s.substr(0, s[lineSize - 1] == '\n' ? lineSize - 1 : lineSize);
                    s = s.substr(lineSize);
                }
            }
        }
    };
}

int runApplication(int argc, char* argv[])
{
    Platform::init();

#ifdef __APPLE__
    setenv("OSG_GL_TEXTURE_STORAGE", "OFF", 0);
#endif

    osg::setNotifyHandler(new OSGLogHandler());
    Files::ConfigurationManager cfgMgr;
    std::unique_ptr<OMW::Engine> engine = std::make_unique<OMW::Engine>(cfgMgr);

    engine->setRecastMaxLogLevel(Debug::getRecastMaxLogLevel());

    if (parseOptions(argc, argv, *engine, cfgMgr))
    {
        MWLua::setKineticSwitchesDefaultPath(cfgMgr.getUserDataPath() / "kinetic-switches.cfg");
        {
            std::error_code ec;
            const std::filesystem::path defaultRagdollDir = cfgMgr.getLocalPath() / "ragdoll";
            if (std::filesystem::is_directory(defaultRagdollDir, ec))
                MWPhysics::PhysicsSystem::setDefaultRagdollDir(defaultRagdollDir);
        }
        if (!Misc::checkRequiredOSGPluginsArePresent())
            return 1;

        engine->go();
    }

    return 0;
}

#ifdef ANDROID
extern "C" int SDL_main(int argc, char** argv)
#else
int main(int argc, char** argv)
#endif
{
    return Debug::wrapApplication(&runApplication, argc, argv, "OpenMW");
}

// Platform specific for Windows when there is no console built into the executable.
// Windows will call the WinMain function instead of main in this case, the normal
// main function is then called with the __argc and __argv parameters.
#if defined(_WIN32) && !defined(_CONSOLE)
int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE hPrevInstance, LPSTR lpCmdLine, int nShowCmd)
{
    return main(__argc, __argv);
}
#endif
