# Add sources
target_sources(${PROJECT_NAME}
               PRIVATE
               ${CMAKE_CURRENT_SOURCE_DIR}/extractor_base.h
               ${CMAKE_CURRENT_SOURCE_DIR}/extractor_base.cc
               ${CMAKE_CURRENT_SOURCE_DIR}/clidd_extractor.h
               ${CMAKE_CURRENT_SOURCE_DIR}/clidd_extractor.cc
               ${CMAKE_CURRENT_SOURCE_DIR}/orb_params.h
               ${CMAKE_CURRENT_SOURCE_DIR}/orb_extractor.h
               ${CMAKE_CURRENT_SOURCE_DIR}/orb_impl.h
               ${CMAKE_CURRENT_SOURCE_DIR}/orb_params.cc
               ${CMAKE_CURRENT_SOURCE_DIR}/orb_extractor.cc
               ${CMAKE_CURRENT_SOURCE_DIR}/orb_impl.cc)

if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
    target_sources(${PROJECT_NAME}
                   PRIVATE
                   ${CMAKE_CURRENT_SOURCE_DIR}/liftfeat_extractor.h
                   ${CMAKE_CURRENT_SOURCE_DIR}/liftfeat_extractor.cc)
endif()

# Install headers
file(GLOB HEADERS "${CMAKE_CURRENT_SOURCE_DIR}/*.h")
install(FILES ${HEADERS}
        DESTINATION ${STELLA_VSLAM_INCLUDE_INSTALL_DIR}/feature)
