include_guard(GLOBAL)

include(NtripSdkResolver)
include(SdkCommon)

function(lingao_prepare_ntrip_sdk)
    lingao_collect_ntrip_sdk_hints(_ntrip_hints)
    lingao_try_find_package(lingao_ntrip_sdk "${_ntrip_hints}" _ntrip_found_local)
    if(_ntrip_found_local)
        message(STATUS "[lingao_gnss_driver] 使用本地/显式 NTRIP SDK: ${lingao_ntrip_sdk_DIR}")
        return()
    endif()

    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../lingao_ntrip_sdk/CMakeLists.txt")
        message(STATUS "[lingao_gnss_driver] 使用同级目录 lingao_ntrip_sdk")
        set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
        set(BUILD_DEMO OFF CACHE BOOL "" FORCE)
        add_subdirectory(
            "${CMAKE_CURRENT_SOURCE_DIR}/../lingao_ntrip_sdk"
            "${CMAKE_CURRENT_BINARY_DIR}/lingao_ntrip_sdk"
        )
        return()
    endif()

    if(LINGAO_GNSS_ALLOW_GIT_FETCH AND NOT "${LINGAO_NTRIP_SDK_GIT_URL}" STREQUAL "")
        message(STATUS "[lingao_gnss_driver] 本地未找到 NTRIP SDK，尝试 Git 预编译包: ${LINGAO_NTRIP_SDK_GIT_URL} (${LINGAO_NTRIP_SDK_GIT_TAG})")
        lingao_fetch_git_prebuilt_hints(
            _ntrip_git_hints
            lingao_ntrip_sdk
            "${LINGAO_NTRIP_SDK_GIT_URL}"
            "${LINGAO_NTRIP_SDK_GIT_TAG}"
        )
        lingao_try_find_package(lingao_ntrip_sdk "${_ntrip_git_hints}" _ntrip_found_git_prebuilt)
        if(_ntrip_found_git_prebuilt)
            message(STATUS "[lingao_gnss_driver] 使用 Git 预编译 NTRIP SDK: ${lingao_ntrip_sdk_DIR}")
            return()
        endif()

        message(STATUS "[lingao_gnss_driver] 预编译包不可用，回退 Git 源码构建: ${LINGAO_NTRIP_SDK_GIT_URL}")
        include(FetchContent)
        FetchContent_Declare(lingao_ntrip_sdk
            GIT_REPOSITORY "${LINGAO_NTRIP_SDK_GIT_URL}"
            GIT_TAG        "${LINGAO_NTRIP_SDK_GIT_TAG}"
        )
        FetchContent_MakeAvailable(lingao_ntrip_sdk)
        return()
    endif()

    message(FATAL_ERROR
        "lingao_ntrip_sdk 未找到！\n"
        "请确保以下任一条件满足：\n"
        "  1. SDK 已安装且可被 find_package 找到\n"
        "  2. 设置 LINGAO_NTRIP_SDK_ROOT 或环境变量 LINGAO_NTRIP_SDK_ROOT\n"
        "  3. SDK 源码在同级目录 ../lingao_ntrip_sdk/\n"
        "  4. 设置 LINGAO_GNSS_ALLOW_GIT_FETCH=ON 和 LINGAO_NTRIP_SDK_GIT_URL"
    )
endfunction()

function(lingao_resolve_ntrip_link_target out_target)
    if(TARGET lingao::lingao_ntrip_sdk)
        set(${out_target} lingao::lingao_ntrip_sdk PARENT_SCOPE)
    elseif(TARGET lingao_ntrip_sdk)
        set(${out_target} lingao_ntrip_sdk PARENT_SCOPE)
    else()
        message(FATAL_ERROR "未找到可链接的 NTRIP SDK 目标")
    endif()
endfunction()
