# Predeclare host tools so target Qt5 exports do not select RISC-V executables.
if(NOT CMAKE_CROSSCOMPILING OR NOT EXISTS
    "${CMAKE_SYSROOT}/usr/lib/riscv64-linux-gnu/cmake/Qt5Core/Qt5CoreConfig.cmake")
  return()
endif()

foreach(_k1_qt_tool qmake moc rcc uic)
  if(NOT TARGET Qt5::${_k1_qt_tool})
    find_program(_k1_qt_${_k1_qt_tool}
      NAMES ${_k1_qt_tool}
      PATHS /usr/lib/qt5/bin /usr/lib/x86_64-linux-gnu/qt5/bin
      NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
    if(NOT _k1_qt_${_k1_qt_tool})
      message(FATAL_ERROR "Missing host Qt5 ${_k1_qt_tool}; install qtbase5-dev-tools and qt5-qmake-bin in WSL")
    endif()
    add_executable(Qt5::${_k1_qt_tool} IMPORTED GLOBAL)
    set_target_properties(Qt5::${_k1_qt_tool} PROPERTIES
      IMPORTED_LOCATION "${_k1_qt_${_k1_qt_tool}}")
  endif()
endforeach()
get_target_property(QT_MOC_EXECUTABLE Qt5::moc IMPORTED_LOCATION)
