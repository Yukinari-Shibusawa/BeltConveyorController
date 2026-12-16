cmake_minimum_required(VERSION 3.16)

project(BeltConveyorController LANGUAGES CXX)

# Dependencies are downloaded automatically with FetchContent.
# To use local checkouts instead, set MARLIN_CONTROLLER_SOURCE_DIR and/or
# EASY_MACHINE_LANGUAGE_SOURCE_DIR. To pin a version, set the *_GIT_TAG variables
# to a branch, tag or commit hash.
include(FetchContent)

set(MARLIN_CONTROLLER_SOURCE_DIR "" CACHE PATH
    "Use this local MarlinController checkout instead of downloading it")
set(MARLIN_CONTROLLER_GIT_REPOSITORY
    "https://github.com/Yukinari-Shibusawa/MarlinController.git" CACHE STRING
    "Git repository to download MarlinController from")
set(MARLIN_CONTROLLER_GIT_TAG "main" CACHE STRING
    "Branch, tag or commit of MarlinController to download")

set(EASY_MACHINE_LANGUAGE_SOURCE_DIR "" CACHE PATH
    "Use this local EasyMachineLanguage checkout instead of downloading it")
set(EASY_MACHINE_LANGUAGE_GIT_REPOSITORY
    "https://github.com/Yukinari-Shibusawa/EasyMachineLanguage.git" CACHE STRING
    "Git repository to download EasyMachineLanguage from")
set(EASY_MACHINE_LANGUAGE_GIT_TAG "main" CACHE STRING
    "Branch, tag or commit of EasyMachineLanguage to download")

if(MARLIN_CONTROLLER_SOURCE_DIR)
    if(NOT EXISTS "${MARLIN_CONTROLLER_SOURCE_DIR}/CMakeLists.txt")
        message(FATAL_ERROR
            "MarlinController was not found at '${MARLIN_CONTROLLER_SOURCE_DIR}'.")
    endif()
    add_subdirectory(
        "${MARLIN_CONTROLLER_SOURCE_DIR}"
        "${CMAKE_CURRENT_BINARY_DIR}/marlincontroller"
    )
else()
    FetchContent_Declare(marlin_controller
        GIT_REPOSITORY "${MARLIN_CONTROLLER_GIT_REPOSITORY}"
        GIT_TAG        "${MARLIN_CONTROLLER_GIT_TAG}"
    )
    FetchContent_MakeAvailable(marlin_controller)
endif()

if(EASY_MACHINE_LANGUAGE_SOURCE_DIR)
    if(NOT EXISTS "${EASY_MACHINE_LANGUAGE_SOURCE_DIR}/CMakeLists.txt")
        message(FATAL_ERROR
            "EasyMachineLanguage was not found at '${EASY_MACHINE_LANGUAGE_SOURCE_DIR}'.")
    endif()
    add_subdirectory(
        "${EASY_MACHINE_LANGUAGE_SOURCE_DIR}"
        "${CMAKE_CURRENT_BINARY_DIR}/easymachinelanguage"
    )
else()
    FetchContent_Declare(easy_machine_language
        GIT_REPOSITORY "${EASY_MACHINE_LANGUAGE_GIT_REPOSITORY}"
        GIT_TAG        "${EASY_MACHINE_LANGUAGE_GIT_TAG}"
    )
    FetchContent_MakeAvailable(easy_machine_language)
endif()

add_library(beltcontroller_core
    src/BeltConveyorController.cpp
    src/LiveMotionExecutor.cpp
)
add_library(beltcontroller::core ALIAS beltcontroller_core)

target_include_directories(beltcontroller_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(beltcontroller_core PUBLIC cxx_std_17)
target_link_libraries(beltcontroller_core
    PUBLIC marlincontroller
    PRIVATE EasyMachineLanguage::easy_machine_language
)

add_executable(belt_conveyor_controller src/main.cpp)
target_link_libraries(belt_conveyor_controller PRIVATE beltcontroller::core)

include(CTest)
if(BUILD_TESTING)
    add_executable(beltcontroller_tests tests/BeltConveyorControllerTests.cpp)
    target_link_libraries(beltcontroller_tests PRIVATE beltcontroller::core)
    add_test(NAME beltcontroller_tests COMMAND beltcontroller_tests)
endif()

include(GNUInstallDirs)
install(TARGETS beltcontroller_core belt_conveyor_controller
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
