#include "store_copy.hpp"

#include <algorithm>
#include <fstream>
#include <map>
#include <system_error>

#include "kcds/launcher/json.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#include <ShlObj.h>
#endif

namespace kcds::runtime::launch {
namespace {

namespace fs = std::filesystem;
namespace json = kcds::launcher::json;

constexpr std::size_t kMaximumManifestBytes = 1024 * 1024;
constexpr std::size_t kMaximumJournalBytes = 16 * 1024 * 1024;

json::Value parse_manifest(std::string_view text) {
  if (text.starts_with("\xEF\xBB\xBF")) {
    text.remove_prefix(3);
  }
  json::Value value;
  std::string error;
  if (text.empty() || text.size() > kMaximumManifestBytes ||
      !json::parse(std::string(text), {kMaximumManifestBytes, 32}, value, error)) {
    return {};
  }
  return value;
}

std::string read_file(const fs::path& path, std::size_t limit = kMaximumManifestBytes) {
  std::error_code ec;
  const auto size = fs::file_size(path, ec);
  if (ec || size == 0 || size > limit) {
    return {};
  }
  std::ifstream input(path, std::ios::binary);
  std::string text(static_cast<std::size_t>(size), '\0');
  if (!input.read(text.data(), static_cast<std::streamsize>(size))) {
    return {};
  }
  return text;
}

const std::string& field(const json::Value& record, const char* key, const char* alias = nullptr) {
  const auto& value = record.member(key).string();
  return alias && value.empty() ? record.member(alias).string() : value;
}

std::optional<EpicIds> ids_from(const std::string& app, const std::string& catalog_namespace,
                                const std::string& item) {
  if (app.empty() || catalog_namespace.empty() || item.empty()) {
    return std::nullopt;
  }
  return EpicIds{app, catalog_namespace, item};
}

std::optional<EpicIds> legacy_ids(const json::Value& record) {
  return ids_from(field(record, "AppName"), field(record, "CatalogNamespace"),
                  field(record, "CatalogItemId"));
}

bool matches_root(const fs::path& root, const std::string& location) {
  if (location.empty() || location.find('\0') != std::string::npos) {
    return false;
  }
  try {
    std::error_code ec;
    return fs::equivalent(root, fs::path(std::u8string(location.begin(), location.end())), ec);
  } catch (const std::system_error&) {
    // Invalid UTF-8 cannot be converted to a Windows path.
    return false;
  }
}

template <typename Lookup>
std::optional<EpicIds> scan_manifests(const fs::path& folder, const fs::path& extension,
                                      Lookup lookup) {
  std::error_code ec;
  for (fs::directory_iterator it(folder, ec), end; !ec && it != end; it.increment(ec)) {
    if (it->path().extension() == extension) {
      if (auto ids = lookup(parse_manifest(read_file(it->path())))) {
        return ids;
      }
    }
  }
  return std::nullopt;
}

std::optional<EpicIds> eosh_ids(const fs::path& root, const fs::path& folder) {
  std::optional<EpicIds> fallback;
  auto installed =
      scan_manifests(folder, ".egi", [&](const json::Value& manifest) -> std::optional<EpicIds> {
        const auto& record = manifest.member("v4");
        if (matches_root(root, field(record, "dir"))) {
          auto ids = ids_from(field(record, "artifactId"), field(record, "sandboxId"),
                              field(record, "itemId"));
          if (field(record, "state") == "Installed") {
            return ids;
          }
          if (ids && !fallback) {
            fallback = std::move(ids);
          }
        }
        return std::nullopt;
      });
  return installed ? installed : fallback;
}

std::optional<EpicIds> journal_ids(const fs::path& root, const fs::path& folder) {
  const auto text = read_file(folder / "installations.jsonl", kMaximumJournalBytes);
  std::string_view remaining(text);
  struct Installation {
    std::size_t offset;
    EpicIds ids;
  };
  // Only keep live matches. A later move or deletion also invalidates a previous match.
  std::map<std::string, Installation> live;
  while (!remaining.empty()) {
    const auto offset = text.size() - remaining.size();
    const auto end = remaining.find('\n');
    const auto record = parse_manifest(remaining.substr(0, end));
    remaining.remove_prefix(end == std::string_view::npos ? remaining.size() : end + 1);
    const auto& id = field(record, "installationId");
    if (id.empty()) {
      continue;
    }
    live.erase(id);
    if (record.member("deleted").boolean() ||
        (record.has("complete") && !record.member("complete").boolean()) ||
        !matches_root(root, field(record, "dir", "path"))) {
      continue;
    }
    auto ids = ids_from(field(record, "artifactId", "appName"),
                        field(record, "namespace", "sandboxId"), field(record, "itemId"));
    if (ids) {
      live.emplace(id, Installation{offset, std::move(*ids)});
    }
  }
  if (live.empty()) {
    return std::nullopt;
  }
  const auto latest = std::max_element(live.begin(), live.end(), [](const auto& a, const auto& b) {
    return a.second.offset < b.second.offset;
  });
  return latest->second.ids;
}

std::optional<EpicIds> installation_list_ids(const fs::path& root, const fs::path& file) {
  const auto document = parse_manifest(read_file(file));
  const auto& list = document.member("InstallationList");
  for (std::size_t index = 0; index < list.size(); ++index) {
    const auto& record = list.at(index);
    if (matches_root(root, field(record, "InstallLocation"))) {
      if (auto ids = ids_from(field(record, "AppName", "ArtifactId"), field(record, "NamespaceId"),
                              field(record, "ItemId"))) {
        return ids;
      }
    }
  }
  return std::nullopt;
}

#ifdef _WIN32
fs::path data_folder(const wchar_t* variable, REFKNOWNFOLDERID id, const wchar_t* fallback) {
  std::wstring value(32768, L'\0');
  const DWORD length =
      GetEnvironmentVariableW(variable, value.data(), static_cast<DWORD>(value.size()));
  if (length > 0 && length < value.size()) {
    value.resize(length);
    return value;
  }
  PWSTR known = nullptr;
  const auto result = SHGetKnownFolderPath(id, 0, nullptr, &known);
  fs::path path = SUCCEEDED(result) ? known : fallback;
  CoTaskMemFree(known);
  return path;
}

fs::path epic_app_data_path() {
  std::wstring path(32768, L'\0');
  DWORD bytes = static_cast<DWORD>(path.size() * sizeof(wchar_t));
  if (RegGetValueW(HKEY_CURRENT_USER, L"Software\\Epic Games\\EpicGamesLauncher", L"AppDataPath",
                   RRF_RT_REG_SZ, nullptr, path.data(), &bytes) != ERROR_SUCCESS) {
    return {};
  }
  return path.c_str();
}
#endif

bool has_file_with_extension(const fs::path& folder, const fs::path& prefix,
                             const fs::path& extension) {
  std::error_code ec;
  for (fs::directory_iterator it(folder, ec), end; !ec && it != end; it.increment(ec)) {
    const fs::path name = it->path().filename();
    if (name.extension() == extension && name.native().starts_with(prefix.native()) &&
        it->is_regular_file(ec)) {
      return true;
    }
  }
  return false;
}

bool path_exists(const fs::path& path) {
  std::error_code ec;
  return fs::exists(path, ec);
}

void append_uri_component(std::string& out, const std::string& text) {
  constexpr char kHex[] = "0123456789ABCDEF";
  for (const char c : text) {
    const auto byte = static_cast<unsigned char>(c);
    const bool unreserved = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                            (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' || c == '~';
    if (unreserved) {
      out.push_back(c);
    } else {
      out.push_back('%');
      out.push_back(kHex[byte >> 4]);
      out.push_back(kHex[byte & 0x0F]);
    }
  }
}

}  // namespace

const char* store_name(Store store) {
  switch (store) {
    case Store::Steam:
      return "Steam";
    case Store::Epic:
      return "Epic Games Store";
    case Store::Gog:
      return "GOG";
    case Store::MsStore:
      return "Microsoft Store";
  }
  return "Steam";
}

Store store_of_install(const fs::path& root, const fs::path& exe_path) {
  const auto store = store_of_install(root, exe_path, std::nullopt);
  if (store == Store::MsStore || store == Store::Epic) {
    return store;
  }
  const auto paths = epic_data_paths();
  if (find_epic_ids(root, paths.program_data, paths.local_app_data, paths.app_data_path)) {
    return Store::Epic;
  }
  return store;
}

Store store_of_install(const fs::path& root, const fs::path& exe_path,
                       const std::optional<EpicIds>& epic_ids) {
  if (path_exists(root / "appxmanifest.xml") || path_exists(root / "MicrosoftGame.config")) {
    return Store::MsStore;
  }
  const auto bin = exe_path.parent_path();
  auto build = bin.filename().native();
  for (auto& c : build) {
    if (c >= 'A' && c <= 'Z') {
      c = static_cast<fs::path::value_type>(c + ('a' - 'A'));
    }
  }
  if (path_exists(root / ".egstore") || epic_ids || build == fs::path("win64mastermasteregspgo")) {
    return Store::Epic;
  }
  if (has_file_with_extension(root, "goggame-", ".info")) {
    return Store::Gog;
  }
  if (!bin.empty() && !path_exists(bin / "steam_api64.dll") &&
      path_exists(bin / "EOSSDK-Win64-Shipping.dll")) {
    return Store::Epic;
  }
  return Store::Steam;
}

std::optional<EpicIds> parse_epic_ids(std::string_view json) {
  return legacy_ids(parse_manifest(json));
}

std::string epic_install_location(std::string_view json) {
  return field(parse_manifest(json), "InstallLocation");
}

std::string epic_launch_uri(const EpicIds& ids) {
  std::string uri = "com.epicgames.launcher://apps/";
  append_uri_component(uri, ids.catalog_namespace);
  uri += "%3A";
  append_uri_component(uri, ids.catalog_item);
  uri += "%3A";
  append_uri_component(uri, ids.app_name);
  uri += "?action=launch&silent=true";
  return uri;
}

EpicDataPaths epic_data_paths() {
#ifdef _WIN32
  return {data_folder(L"ProgramData", FOLDERID_ProgramData, L"C:\\ProgramData"),
          data_folder(L"LOCALAPPDATA", FOLDERID_LocalAppData, L""), epic_app_data_path()};
#else
  return {};
#endif
}

std::optional<EpicIds> find_epic_ids(const fs::path& root, const fs::path& program_data) {
  return find_epic_ids(root, program_data, {});
}

std::optional<EpicIds> find_epic_ids(const fs::path& root, const fs::path& program_data,
                                     const fs::path& local_app_data,
                                     const fs::path& app_data_path) {
  if (auto ids = scan_manifests(root / ".egstore", ".mancpn", legacy_ids)) {
    return ids;
  }
  const auto epic = program_data / "Epic";
  if (!program_data.empty()) {
    const auto manifests = epic / "EpicGamesLauncher" / "Data" / "Manifests";
    if (auto ids = scan_manifests(manifests, ".item", [&](const json::Value& record) {
          return matches_root(root, field(record, "InstallLocation")) ? legacy_ids(record)
                                                                      : std::nullopt;
        })) {
      return ids;
    }
    const auto installed = epic / "EpicOnlineServicesShared" / "InstallHelper" / "InstalledItems";
    if (auto ids = eosh_ids(root, installed)) {
      return ids;
    }
  }
  if (!app_data_path.empty()) {
    if (auto ids = journal_ids(root, app_data_path)) {
      return ids;
    }
    if (auto ids = journal_ids(root, app_data_path / "com.epicgames.eglv2")) {
      return ids;
    }
  }
  if (!local_app_data.empty()) {
    if (auto ids = journal_ids(root, local_app_data / "com.epicgames.eglv2")) {
      return ids;
    }
  }
  if (!program_data.empty()) {
    return installation_list_ids(root, epic / "UnrealEngineLauncher" / "LauncherInstalled.dat");
  }
  return std::nullopt;
}

}  // namespace kcds::runtime::launch
