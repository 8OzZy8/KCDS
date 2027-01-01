#pragma once
// Which store a game install comes from, read from what each store leaves in the install root,
// and the Epic Games Store's ids for starting a copy through the Epic launcher. The text parsing
// is portable, so it is tested on every platform.
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace kcds::runtime::launch {

enum class Store {
  Steam,    // started directly with the Steam app context (also any install no other store marks)
  Epic,     // started through the Epic launcher, which signs the game in
  Gog,      // <root>\goggame-<id>.info: DRM-free, started directly
  MsStore,  // a Windows package manifest (store_package.hpp)
};

const char* store_name(Store store);

// The ids the Epic launcher starts a game by.
struct EpicIds {
  std::string app_name;
  std::string catalog_namespace;
  std::string catalog_item;
};

// The store of the install at root (<root>\Bin\<build>\KingdomCome.exe). A caller that
// also needs the launch ids can pass the result of its lookup to avoid scanning twice.
Store store_of_install(const std::filesystem::path& root,
                       const std::filesystem::path& exe_path = {});
Store store_of_install(const std::filesystem::path& root, const std::filesystem::path& exe_path,
                       const std::optional<EpicIds>& epic_ids);

// The ids in an Epic install's .egstore\*.mancpn file or in an Epic launcher manifest
// (%ProgramData%\Epic\EpicGamesLauncher\Data\Manifests\*.item); nullopt when one is missing.
std::optional<EpicIds> parse_epic_ids(std::string_view json);

// The InstallLocation of an Epic launcher manifest, or empty.
std::string epic_install_location(std::string_view json);

// com.epicgames.launcher://apps/<namespace>%3A<item>%3A<app>?action=launch&silent=true
std::string epic_launch_uri(const EpicIds& ids);

// Look in .egstore, legacy launcher manifests, EOSH, the V2 journal and finally the
// launcher installation list. Empty data paths disable the corresponding sources.
std::optional<EpicIds> find_epic_ids(const std::filesystem::path& root,
                                     const std::filesystem::path& program_data,
                                     const std::filesystem::path& local_app_data,
                                     const std::filesystem::path& app_data_path = {});
std::optional<EpicIds> find_epic_ids(const std::filesystem::path& root,
                                     const std::filesystem::path& program_data);

// Use the machine's ProgramData and the current user's LocalAppData and Epic AppDataPath.
struct EpicDataPaths {
  std::filesystem::path program_data;
  std::filesystem::path local_app_data;
  std::filesystem::path app_data_path;
};

EpicDataPaths epic_data_paths();

}  // namespace kcds::runtime::launch
