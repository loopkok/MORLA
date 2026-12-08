cmake_minimum_required(VERSION 3.8)
project(robot_description)

find_package(ament_cmake REQUIRED)

# Materialize old package:// paths from their owning packages. Stage real files
# so regular and symlink installs both preserve the old relative mesh layout.
set(compat_share "${CMAKE_CURRENT_BINARY_DIR}/compat_share")
foreach(asset_package IN ITEMS astral_description cr5_description nero_description
    morla_wuji_description xhand_description xnero_workstation_description)
  find_package(${asset_package} REQUIRED)
  get_filename_component(asset_share "${${asset_package}_DIR}" DIRECTORY)
  get_filename_component(asset_prefix "${asset_share}/../.." ABSOLUTE)
  ament_index_get_resource(asset_paths morla_legacy_assets "${asset_package}" PREFIX_PATH "${asset_prefix}")
  string(REPLACE "\n" ";" asset_paths "${asset_paths}")
  foreach(relative IN LISTS asset_paths)
    if(NOT relative)
      continue()
    endif()
    if(IS_ABSOLUTE "${relative}" OR relative MATCHES "(^|/)\\.\\.(/|$)")
      message(FATAL_ERROR "Invalid legacy asset path: ${relative}")
    endif()
    get_filename_component(parent "${relative}" DIRECTORY)
    get_filename_component(source "${asset_share}/${relative}" REALPATH)
    file(COPY "${source}" DESTINATION "${compat_share}/${parent}")
  endforeach()
endforeach()
# Keep the compatibility view self-contained even under ament's symlink install.
install(CODE "file(INSTALL DESTINATION \"\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}\" TYPE DIRECTORY FILES \"${compat_share}/\")")

install(DIRECTORY config/asset_manifests DESTINATION share/${PROJECT_NAME}/config)
install(FILES config/asset_manifest.yaml DESTINATION share/${PROJECT_NAME}/config)
install(FILES docs/license_provenance.md DESTINATION share/${PROJECT_NAME}/docs)
install(FILES scripts/check_assets.py scripts/composable_scene.py DESTINATION share/${PROJECT_NAME}/scripts)

ament_package()
