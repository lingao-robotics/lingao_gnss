include_guard(GLOBAL)

include(XrtkSdkResolver)
include(SdkCommon)

function(lingao_prepare_xrtk_sdk)
    lingao_collect_xrtk_sdk_hints(_xrtk_hints)
    lingao_try_find_package(lingao_xrtk_sdk "${_xrtk_hints}" _xrtk_found_local)
    if(_xrtk_found_local)
        message(STATUS "[lingao_gnss_driver] 使用本地/显式 XRTK SDK: ${lingao_xrtk_sdk_DIR}")
        return()
    endif()

    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../lingao_xrtk_sdk/CMakeLists.txt")
        message(STATUS "[lingao_gnss_driver] 使用同级目录 lingao_xrtk_sdk")
        set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
        set(BUILD_DEMO OFF CACHE BOOL "" FORCE)
        set(BUILD_DEMOS OFF CACHE BOOL "" FORCE)
        add_subdirectory(
            "${CMAKE_CURRENT_SOURCE_DIR}/../lingao_xrtk_sdk"
            "${CMAKE_CURRENT_BINARY_DIR}/lingao_xrtk_sdk"
        )
        return()
    endif()

    if(LINGAO_GNSS_ALLOW_GIT_FETCH AND NOT "${LINGAO_XRTK_SDK_GIT_URL}" STREQUAL "")
        message(STATUS "[lingao_gnss_driver] 本地未找到 XRTK SDK，尝试 Git 预编译包: ${LINGAO_XRTK_SDK_GIT_URL} (${LINGAO_XRTK_SDK_GIT_TAG})")
        lingao_fetch_git_prebuilt_hints(
            _xrtk_git_hints
            lingao_xrtk_sdk
            "${LINGAO_XRTK_SDK_GIT_URL}"
            "${LINGAO_XRTK_SDK_GIT_TAG}"
        )
        lingao_try_find_package(lingao_xrtk_sdk "${_xrtk_git_hints}" _xrtk_found_git_prebuilt)
        if(_xrtk_found_git_prebuilt)
            message(STATUS "[lingao_gnss_driver] 使用 Git 预编译 XRTK SDK: ${lingao_xrtk_sdk_DIR}")
            return()
        endif()

        message(STATUS "[lingao_gnss_driver] 预编译包不可用，回退 Git 源码构建: ${LINGAO_XRTK_SDK_GIT_URL}")
        include(FetchContent)
        FetchContent_Declare(lingao_xrtk_sdk
            GIT_REPOSITORY "${LINGAO_XRTK_SDK_GIT_URL}"
            GIT_TAG        "${LINGAO_XRTK_SDK_GIT_TAG}"
        )
        FetchContent_MakeAvailable(lingao_xrtk_sdk)
        return()
    endif()

    message(FATAL_ERROR
        "lingao_xrtk_sdk 未找到！\n"
        "请确保以下任一条件满足：\n"
        "  1. SDK 已安装且可被 find_package 找到\n"
        "  2. 设置 LINGAO_XRTK_SDK_ROOT 或环境变量 LINGAO_XRTK_SDK_ROOT\n"
        "  3. SDK 源码在同级目录 ../lingao_xrtk_sdk/\n"
        "  4. 设置 LINGAO_GNSS_ALLOW_GIT_FETCH=ON 和 LINGAO_XRTK_SDK_GIT_URL"
    )
endfunction()

function(lingao_resolve_xrtk_link_target out_target)
    if(TARGET lingao::xrtk_sdk)
        set(${out_target} lingao::xrtk_sdk PARENT_SCOPE)
    elseif(TARGET lingao::lingao_xrtk_sdk)
        set(${out_target} lingao::lingao_xrtk_sdk PARENT_SCOPE)
    elseif(TARGET lingao_xrtk_sdk)
        set(${out_target} lingao_xrtk_sdk PARENT_SCOPE)
    else()
        message(FATAL_ERROR "未找到可链接的 XRTK SDK 目标")
    endif()
endfunction()
