include_guard(GLOBAL)

include(FetchContent)

function(_lingao_has_pkg_config prefix pkg out_var)
    if("${prefix}" STREQUAL "")
        set(${out_var} FALSE PARENT_SCOPE)
        return()
    endif()

    if(EXISTS "${prefix}/lib/cmake/${pkg}/${pkg}-config.cmake")
        set(${out_var} TRUE PARENT_SCOPE)
    else()
        set(${out_var} FALSE PARENT_SCOPE)
    endif()
endfunction()

function(lingao_try_find_package pkg hint_paths out_found)
    set(_found FALSE)

    # 严格按 hints 顺序尝试，避免被环境中的其他前缀意外抢占。
    foreach(_hint IN LISTS hint_paths)
        if("${_hint}" STREQUAL "")
            continue()
        endif()

        _lingao_has_pkg_config("${_hint}" "${pkg}" _has_cfg)
        if(NOT _has_cfg)
            continue()
        endif()

        find_package(${pkg} QUIET CONFIG HINTS "${_hint}" NO_DEFAULT_PATH)
        if(${pkg}_FOUND)
            set(_found TRUE)
            break()
        endif()
    endforeach()

    # 兜底：允许标准搜索路径（系统安装 / CMAKE_PREFIX_PATH 等）。
    if(NOT _found)
        if("${hint_paths}" STREQUAL "")
            find_package(${pkg} QUIET CONFIG)
        else()
            find_package(${pkg} QUIET CONFIG HINTS ${hint_paths})
        endif()
        if(${pkg}_FOUND)
            set(_found TRUE)
        endif()
    endif()

    set(${out_found} ${_found} PARENT_SCOPE)
endfunction()

function(lingao_collect_release_hints out_var pkg repo_dir)
    set(_hints "")

    set(_prefix_candidates
        "${repo_dir}/release/${pkg}"
        "${repo_dir}/${pkg}"
        "${repo_dir}"
    )

    foreach(_prefix IN LISTS _prefix_candidates)
        _lingao_has_pkg_config("${_prefix}" "${pkg}" _has_cfg)
        if(_has_cfg)
            list(APPEND _hints "${_prefix}")
        endif()
    endforeach()

    # 兼容 release 目录下的 tar.gz 预编译包。
    set(_tar_candidates
        "${repo_dir}/release/${pkg}.tar.gz"
        "${repo_dir}/${pkg}.tar.gz"
    )

    foreach(_tar_path IN LISTS _tar_candidates)
        if(NOT EXISTS "${_tar_path}")
            continue()
        endif()

        set(_extract_dir "${CMAKE_BINARY_DIR}/_sdk_cache/${pkg}")
        file(REMOVE_RECURSE "${_extract_dir}")
        file(MAKE_DIRECTORY "${_extract_dir}")

        execute_process(
            COMMAND "${CMAKE_COMMAND}" -E tar xzf "${_tar_path}"
            WORKING_DIRECTORY "${_extract_dir}"
            RESULT_VARIABLE _extract_ret
            OUTPUT_QUIET
            ERROR_QUIET
        )

        if(NOT _extract_ret EQUAL 0)
            message(WARNING "[lingao_gnss_driver] 解压 SDK 失败: ${_tar_path}")
            continue()
        endif()

        set(_extract_candidates "${_extract_dir}" "${_extract_dir}/${pkg}")
        file(GLOB _extract_children LIST_DIRECTORIES TRUE "${_extract_dir}/*")
        foreach(_child IN LISTS _extract_children)
            if(IS_DIRECTORY "${_child}")
                list(APPEND _extract_candidates "${_child}")
            endif()
        endforeach()

        foreach(_prefix IN LISTS _extract_candidates)
            _lingao_has_pkg_config("${_prefix}" "${pkg}" _has_cfg)
            if(_has_cfg)
                list(APPEND _hints "${_prefix}")
            endif()
        endforeach()
    endforeach()

    list(REMOVE_DUPLICATES _hints)
    set(${out_var} "${_hints}" PARENT_SCOPE)
endfunction()

function(lingao_fetch_git_prebuilt_hints out_var pkg git_url git_tag)
    if("${git_url}" STREQUAL "")
        set(${out_var} "" PARENT_SCOPE)
        return()
    endif()

    string(REGEX REPLACE "[^A-Za-z0-9_]" "_" _fetch_name "lingao_prebuilt_${pkg}")
    FetchContent_Declare(${_fetch_name}
        GIT_REPOSITORY "${git_url}"
        GIT_TAG        "${git_tag}"
        GIT_SHALLOW    TRUE
        UPDATE_DISCONNECTED TRUE
    )

    FetchContent_GetProperties(${_fetch_name})
    if(NOT ${_fetch_name}_POPULATED)
        FetchContent_Populate(${_fetch_name})
    endif()

    set(_repo_dir "${${_fetch_name}_SOURCE_DIR}")
    lingao_collect_release_hints(_hints "${pkg}" "${_repo_dir}")
    set(${out_var} "${_hints}" PARENT_SCOPE)
endfunction()
