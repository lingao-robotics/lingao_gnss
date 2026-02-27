include_guard(GLOBAL)

function(lingao_collect_ntrip_sdk_hints out_hints)
    set(_ntrip_search_roots "")

    if(NOT "${LINGAO_NTRIP_SDK_ROOT}" STREQUAL "")
        list(APPEND _ntrip_search_roots "${LINGAO_NTRIP_SDK_ROOT}")
    endif()
    if(NOT "$ENV{LINGAO_NTRIP_SDK_ROOT}" STREQUAL "")
        list(APPEND _ntrip_search_roots "$ENV{LINGAO_NTRIP_SDK_ROOT}")
    endif()

    get_filename_component(_src_dir "${CMAKE_CURRENT_SOURCE_DIR}" DIRECTORY)
    get_filename_component(_ws_root "${_src_dir}" DIRECTORY)
    list(APPEND _ntrip_search_roots
        "${_ws_root}/install_isolated"
        "${_ws_root}/install"
    )

    # 支持 workspace/src/lingao_ntrip_sdk 直接放 release 包
    set(_ntrip_local_release_dir "${CMAKE_CURRENT_SOURCE_DIR}/../lingao_ntrip_sdk")
    if(IS_DIRECTORY "${_ntrip_local_release_dir}")
        list(APPEND _ntrip_search_roots "${_ntrip_local_release_dir}")
    endif()

    file(GLOB _ntrip_release_dirs
        LIST_DIRECTORIES true
        "${CMAKE_CURRENT_SOURCE_DIR}/../lingao_ntrip_sdk-*"
    )
    list(SORT _ntrip_release_dirs)
    list(REVERSE _ntrip_release_dirs)
    list(APPEND _ntrip_search_roots ${_ntrip_release_dirs})

    list(REMOVE_DUPLICATES _ntrip_search_roots)
    set(${out_hints} "${_ntrip_search_roots}" PARENT_SCOPE)
endfunction()

function(lingao_resolve_ntrip_sdk_prefix out_prefix)
    lingao_collect_ntrip_sdk_hints(_ntrip_search_roots)

    set(_ntrip_selected_prefix "")
    foreach(_ntrip_root IN LISTS _ntrip_search_roots)
        if(NOT IS_DIRECTORY "${_ntrip_root}")
            continue()
        endif()

        set(_ntrip_cfg "${_ntrip_root}/lib/cmake/lingao_ntrip_sdk/lingao_ntrip_sdk-config.cmake")
        if(NOT EXISTS "${_ntrip_cfg}")
            continue()
        endif()

        set(_ntrip_selected_prefix "${_ntrip_root}")
        break()
    endforeach()

    set(${out_prefix} "${_ntrip_selected_prefix}" PARENT_SCOPE)
endfunction()
