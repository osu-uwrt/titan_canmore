# Don't compile C++ library library if we're running on the device
if (NOT DEFINED PICO_ON_DEVICE)
    add_library(canmore_cpp STATIC)
    set_target_properties(canmore_cpp PROPERTIES VERSION "${PROJECT_VERSION}")
    set_target_properties(canmore_cpp PROPERTIES POSITION_INDEPENDENT_CODE ON)
    set_target_properties(canmore_cpp PROPERTIES CXX_STANDARD 17)

    target_sources(canmore_cpp PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/src/RegMappedClient.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/RegMappedCANClient.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/RegMappedEthernetClient.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/RegMappedServer.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/RemoteTTYStream.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/CANSocket.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/CANTransport.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/CANBus.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/CANBusCannelloni.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/CANBusGsUsb.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/CANBusSlcan.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/MsgAgent.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/MsgClient.cpp
    )

    target_include_directories(canmore PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/include>" # for headers when building
        "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"  # For headers when installing
    )

    target_link_libraries(canmore_cpp PUBLIC canmore)

    # The shared buses run a receive thread each. The flags rather than Threads::Threads, so the ament export works
    set(THREADS_PREFER_PTHREAD_FLAG ON)
    find_package(Threads REQUIRED)
    target_link_libraries(canmore_cpp PUBLIC ${CMAKE_THREAD_LIBS_INIT})

    # gs_usb adapters need libusb. Linked by path so the exported target doesn't need pkg-config's imported target
    find_package(PkgConfig)
    if (PKG_CONFIG_FOUND)
        pkg_check_modules(LIBUSB libusb-1.0)
    endif()
    if (LIBUSB_FOUND)
        target_compile_definitions(canmore_cpp PRIVATE CANMORE_HAS_LIBUSB)
        target_include_directories(canmore_cpp PRIVATE ${LIBUSB_INCLUDE_DIRS})
        target_link_libraries(canmore_cpp PUBLIC ${LIBUSB_LINK_LIBRARIES})
    else()
        message(WARNING "libusb-1.0 not found, canmore_cpp won't support gs_usb adapters")
    endif()

    # Export Library
    include(GNUInstallDirs)
    install(TARGETS canmore_cpp
        EXPORT export_${PROJECT_NAME}
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        INCLUDES DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    )
    # Export include paths
    install(DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/include/"
        EXPORT export_${PROJECT_NAME}
        DESTINATION "include/${PROJECT_NAME}"
        FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h"
    )
endif()
