# 固定版本及校验和；缺包立即报错，不回退到联网下载。
set(_msfslam_archives
  "apache-arrow-18.0.0.tar.gz|abcf1934cd0cdddd33664e9f2d9a251d6c55239d1122ad0ed223b13a583c82a9"
  "xsimd-13.0.0.tar.gz|8bdbbad0c3e7afa38d88d0d484d70a1671a1d8aefff03f4223ab2eb6a41110a3"
  "mimalloc-v2.0.6.tar.gz|9f05c94cc2b017ed13698834ac2a3567b6339a8bde27640df5a1581d49d05ce5")
foreach(_entry IN LISTS _msfslam_archives)
  string(REPLACE "|" ";" _fields "${_entry}")
  list(GET _fields 0 _name)
  list(GET _fields 1 _expected)
  set(_archive "${CMAKE_CURRENT_LIST_DIR}/${_name}")
  if(NOT EXISTS "${_archive}")
    message(FATAL_ERROR "Missing offline dependency: ${_archive}. Restore third_party/archives from this project.")
  endif()
  file(SHA256 "${_archive}" _actual)
  if(NOT _actual STREQUAL _expected)
    message(FATAL_ERROR "Offline dependency checksum mismatch: ${_archive}")
  endif()
endforeach()
