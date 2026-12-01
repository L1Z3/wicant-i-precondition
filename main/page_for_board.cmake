# Writes the settings page for one board. Parts only the WiCAN-EB-FD can use
# are marked in homepage_full.html like this:
#   <!-- eb-fd --> ... <!-- /eb-fd -->   in HTML
#   /* eb-fd */ ... /* /eb-fd */         in script
# The EB-FD's page keeps them; other boards' pages leave them out, saving
# flash. Run by main/CMakeLists.txt as:
#   cmake -D IN=<page> -D OUT=<copy> -D BOARD=<HARDWARE_VER_NAME> -P page_for_board.cmake

cmake_minimum_required(VERSION 3.16)

file(READ "${IN}" page)

# Keeps (keep TRUE, markers included) or cuts each open..close block in
# page_var. Stops the build on a missing, stray or nested marker, on every
# board.
function(cut_marked page_var open close keep)
    set(rest "${${page_var}}")
    set(out "")
    string(LENGTH "${open}" open_len)
    string(LENGTH "${close}" close_len)
    while(TRUE)
        string(FIND "${rest}" "${open}" start)
        string(FIND "${rest}" "${close}" end)
        if(NOT end EQUAL -1 AND (start EQUAL -1 OR end LESS start))
            message(FATAL_ERROR "${IN}: '${close}' without '${open}'")
        endif()
        if(start EQUAL -1)
            break()
        endif()
        if(end EQUAL -1)
            message(FATAL_ERROR "${IN}: '${open}' without '${close}'")
        endif()
        math(EXPR inner_start "${start} + ${open_len}")
        math(EXPR inner_len "${end} - ${inner_start}")
        string(SUBSTRING "${rest}" ${inner_start} ${inner_len} inner)
        string(FIND "${inner}" "${open}" nested)
        if(NOT nested EQUAL -1)
            message(FATAL_ERROR "${IN}: '${open}' inside another '${open}' block")
        endif()

        math(EXPR after "${end} + ${close_len}")
        if(keep)
            string(SUBSTRING "${rest}" 0 ${after} kept)
        else()
            string(SUBSTRING "${rest}" 0 ${start} kept)
        endif()
        string(APPEND out "${kept}")
        string(SUBSTRING "${rest}" ${after} -1 rest)
    endwhile()
    set(${page_var} "${out}${rest}" PARENT_SCOPE)
endfunction()

if(BOARD STREQUAL "eb-fd")
    set(keep TRUE)
else()
    set(keep FALSE)
endif()
cut_marked(page "<!-- eb-fd -->" "<!-- /eb-fd -->" ${keep})
cut_marked(page "/* eb-fd */" "/* /eb-fd */" ${keep})

file(WRITE "${OUT}" "${page}")
