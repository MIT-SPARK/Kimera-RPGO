find_package(Python 3.12 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 CONFIG REQUIRED)

pybind11_add_module(_kimera_rpgo_bindings NO_EXTRAS bindings/kimera_rpgo_bindings.cpp)
target_link_libraries(_kimera_rpgo_bindings PRIVATE kimera_rpgo)

if(SKBUILD)
  set(rpgo_python_install_dir kimera_rpgo)
else()
  set(rpgo_python_install_dir
      lib/python${Python_VERSION_MAJOR}.${Python_VERSION_MINOR}/site-packages/kimera_rpgo)
endif()

install(TARGETS _kimera_rpgo_bindings LIBRARY DESTINATION ${rpgo_python_install_dir}
        COMPONENT python)
install(DIRECTORY src/kimera_rpgo/ DESTINATION ${rpgo_python_install_dir}
        COMPONENT python FILES_MATCHING PATTERN "*.py")
