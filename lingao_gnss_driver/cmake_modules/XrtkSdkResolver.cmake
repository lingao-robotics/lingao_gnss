include_guard(GLOBAL)

function(lingao_collect_xrtk_sdk_hints out_hints)
    set(_xrtk_search_roots "")

    if(NOT "${LINGAO_XRTK_SDK_ROOT}" STREQUAL "")
        list(APPEND _xrtk_search_roots "${LINGAO_XRTK_SDK_ROOT}")
    endif()
    if(NOT "$ENV{LINGAO_XRTK_SDK_ROOT}" STREQUAL "")
        list(APPEND _xrtk_search_roots "$ENV{LINGAO_XRTK_SDK_ROOT}")
    endif()

    get_filename_component(_src_dir "${CMAKE_CURRENT_SOURCE_DIR}" DIRECTORY)
    get_filename_component(_ws_root "${_src_dir}" DIRECTORY)
    list(APPEND _xrtk_search_roots
        "${_ws_root}/install_isolated"
        "${_ws_root}/install"
    )

    # 支持 workspace/src/lingao_xrtk_sdk 直接放 release 包
    set(_xrtk_local_release_dir "${CMAKE_CURRENT_SOURCE_DIR}/../lingao_xrtk_sdk")
    if(IS_DIRECTORY "${_xrtk_local_release_dir}")
        list(APPEND _xrtk_search_roots "${_xrtk_local_release_dir}")
    endif()

    file(GLOB _xrtk_release_dirs
        LIST_DIRECTORIES true
        "${CMAKE_CURRENT_SOURCE_DIR}/../lingao_xrtk_sdk-*"
    )
    list(SORT _xrtk_release_dirs)
    list(REVERSE _xrtk_release_dirs)
    list(APPEND _xrtk_search_roots ${_xrtk_release_dirs})

    list(REMOVE_DUPLICATES _xrtk_search_roots)
    set(${out_hints} "${_xrtk_search_roots}" PARENT_SCOPE)
endfunction()

function(lingao_resolve_xrtk_sdk_prefix out_prefix)
    lingao_collect_xrtk_sdk_hints(_xrtk_search_roots)

    set(_xrtk_selected_prefix "")
    foreach(_xrtk_root IN LISTS _xrtk_search_roots)
        if(NOT IS_DIRECTORY "${_xrtk_root}")
            continue()
        endif()

        set(_xrtk_cfg "${_xrtk_root}/lib/cmake/lingao_xrtk_sdk/lingao_xrtk_sdk-config.cmake")
        if(NOT EXISTS "${_xrtk_cfg}")
            continue()
        endif()

        set(_xrtk_selected_prefix "${_xrtk_root}")
        break()
    endforeach()

    set(${out_prefix} "${_xrtk_selected_prefix}" PARENT_SCOPE)
endfunction()
