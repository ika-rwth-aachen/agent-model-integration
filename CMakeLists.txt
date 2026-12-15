cmake_minimum_required(VERSION 3.5)
project(ikaAgentModel)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Add ika OSI wrapper (and agent)
add_subdirectory(lib/osiWrapper)

# Set a default build type if none was specified
set(default_build_type "Release")
if(EXISTS "${CMAKE_SOURCE_DIR}/.git")
  set(default_build_type "Debug")
endif()

# configure build version
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  message(STATUS "Setting ikaAgentModel build type to '${default_build_type}' as none was specified.")
  set(CMAKE_BUILD_TYPE "${default_build_type}" CACHE
      STRING "Choose the type of build." FORCE)
  # Set the possible values of build type for cmake-gui
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
               "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

# FMU output directory
set(FMU_OUTDIR "${CMAKE_SOURCE_DIR}/lib" CACHE STRING "Fmu output directory")

# Logging
set(PUBLIC_LOGGING OFF CACHE BOOL "Enable logging via FMI logger")
set(PRIVATE_LOGGING OFF CACHE BOOL "Enable private logging to file")
if(WIN32)
	set(PRIVATE_LOG_PATH "C:/TEMP/${PROJECT_NAME}.log" CACHE FILEPATH "Path to write private log file to")
else()
	set(PRIVATE_LOG_PATH "/tmp/${PROJECT_NAME}.log" CACHE FILEPATH "Path to write private log file to")
endif()
set(VERBOSE_FMI_LOGGING OFF CACHE BOOL "Enable detailed FMI function logging")
set(DEBUG_BREAKS OFF CACHE BOOL "Enable debugger traps for debug builds of FMU")

# FMU metadata
# If the agent model project provides a model identifier (reference-driver-models),
# the FMU is named after it, e.g. fsm-braking.fmu
get_property(DRIVER_MODEL_ID GLOBAL PROPERTY REFERENCE_DRIVER_MODEL_ID)
get_property(DRIVER_MODEL_HASH GLOBAL PROPERTY REFERENCE_DRIVER_MODEL_HASH)
set(FMU_NAME "" CACHE STRING
	"Name of the generated FMU file without .fmu (default: model identifier or ${PROJECT_NAME})")
if(DRIVER_MODEL_ID)
	set(FMU_FILE_NAME "${DRIVER_MODEL_ID}")
	set(FMU_MODEL_NAME "ika reference driver model ${DRIVER_MODEL_ID}")
	set(FMU_DESCRIPTION "Reference driver model '${DRIVER_MODEL_ID}' (ika-rwth-aachen/reference-driver-models) packaged as OSMP FMU with OSI input/output")
else()
	set(FMU_FILE_NAME "${PROJECT_NAME}")
	set(FMU_MODEL_NAME "ika agent model")
	set(FMU_DESCRIPTION "ika agent model (ika-rwth-aachen/SimDriver) packaged as OSMP FMU with OSI input/output")
endif()
if(FMU_NAME)
	set(FMU_FILE_NAME "${FMU_NAME}")
endif()

# Timestamp honours SOURCE_DATE_EPOCH for reproducible builds
string(TIMESTAMP FMUTIMESTAMP "%Y-%m-%dT%H:%M:%SZ" UTC)

# The GUID depends on the model description, the FMU name and the model sources,
# so that every model variant and every change results in a different GUID
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/modelDescription.xml" _model_description)
string(SHA1 _guid_seed "${_model_description}${FMU_FILE_NAME}${DRIVER_MODEL_HASH}")
string(UUID FMUGUID NAMESPACE 6ba7b811-9dad-11d1-80b4-00c04fd430c8 NAME "${_guid_seed}" TYPE SHA1)
configure_file(modelDescription.xml ${CMAKE_CURRENT_BINARY_DIR}/modelDescription.xml @ONLY)
message(STATUS "FMU: ${FMU_FILE_NAME}.fmu (GUID ${FMUGUID})")

# Define target library ikaAgentModel
add_library(${PROJECT_NAME} SHARED 
	src/OSMPTrafficAgent.cpp 
	)

target_include_directories(${PROJECT_NAME} PUBLIC
    include
	include/FMI)

if(WIN32)
    target_link_libraries(${PROJECT_NAME}
		PUBLIC osi_wrapper -static-libgcc -static-libstdc++ -static
		)	
elseif(UNIX)
	# Link the C++ runtime statically so that the FMU only depends on the
	# system's glibc and runs on systems with an older libstdc++. Only the FMI
	# functions are exported, otherwise symbols would be resolved against (and
	# mixed with) the libstdc++ or protobuf already loaded by the simulator
	set(FMU_EXPORTS "${CMAKE_CURRENT_SOURCE_DIR}/src/fmu_exports.map")
	target_link_libraries(${PROJECT_NAME}
		PUBLIC osi_wrapper -static-libgcc -static-libstdc++
		PRIVATE "-Wl,--version-script=${FMU_EXPORTS}"
		)
	set_target_properties(${PROJECT_NAME} PROPERTIES LINK_DEPENDS "${FMU_EXPORTS}")
endif()

# Compile definitions
set_target_properties(${PROJECT_NAME} PROPERTIES PREFIX "")
target_compile_definitions(${PROJECT_NAME} PRIVATE "FMU_SHARED_OBJECT")
target_compile_definitions(${PROJECT_NAME} PRIVATE "FMU_GUID=\"{${FMUGUID}}\"")

if(PRIVATE_LOGGING)
	file(TO_NATIVE_PATH ${PRIVATE_LOG_PATH} PRIVATE_LOG_PATH_NATIVE)
	string(REPLACE "\\" "\\\\" PRIVATE_LOG_PATH_ESCAPED ${PRIVATE_LOG_PATH_NATIVE})
	target_compile_definitions(${PROJECT_NAME} PRIVATE
		"PRIVATE_LOG_PATH=\"${PRIVATE_LOG_PATH_ESCAPED}\"")
endif()
target_compile_definitions(${PROJECT_NAME} PRIVATE
	$<$<BOOL:${PUBLIC_LOGGING}>:PUBLIC_LOGGING>
	$<$<BOOL:${VERBOSE_FMI_LOGGING}>:VERBOSE_FMI_LOGGING>
	$<$<BOOL:${DEBUG_BREAKS}>:DEBUG_BREAKS>)

if(WIN32)
	if(CMAKE_SIZEOF_VOID_P EQUAL 8)
		set(FMI_BINARIES_PLATFORM "win64")
	else()
		set(FMI_BINARIES_PLATFORM "win32")
	endif()
elseif(${CMAKE_SYSTEM_NAME} MATCHES "Linux")
	if(CMAKE_SIZEOF_VOID_P EQUAL 8)
		set(FMI_BINARIES_PLATFORM "linux64")
	else()
		set(FMI_BINARIES_PLATFORM "linux32")
	endif()
elseif(${CMAKE_SYSTEM_NAME} MATCHES "Darwin")
	if(CMAKE_SIZEOF_VOID_P EQUAL 8)
		set(FMI_BINARIES_PLATFORM "darwin64")
	else()
		set(FMI_BINARIES_PLATFORM "darwin32")
	endif()
endif()

get_filename_component(Protobuf_REAL_LIBRARY_FILENAME "${Protobuf_LIBRARY}" REALPATH)

add_custom_command(OUTPUT ${FMU_OUTDIR}/${FMU_FILE_NAME}.fmu
	DEPENDS ${PROJECT_NAME}
			${CMAKE_CURRENT_BINARY_DIR}/modelDescription.xml
	COMMAND ${CMAKE_COMMAND} -E remove_directory "${CMAKE_CURRENT_BINARY_DIR}/buildfmu"
	#COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_CURRENT_BINARY_DIR}/buildfmu/sources"
	COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_CURRENT_BINARY_DIR}/buildfmu/binaries/${FMI_BINARIES_PLATFORM}"
	COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_BINARY_DIR}/modelDescription.xml" "${CMAKE_CURRENT_BINARY_DIR}/buildfmu"
	COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:${PROJECT_NAME}> "${CMAKE_CURRENT_BINARY_DIR}/buildfmu/binaries/${FMI_BINARIES_PLATFORM}"
	#COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:open_simulation_interface> "${CMAKE_CURRENT_BINARY_DIR}/buildfmu/binaries/${FMI_BINARIES_PLATFORM}"
	#COMMAND ${CMAKE_COMMAND} -E copy "${Protobuf_REAL_LIBRARY_FILENAME}" "${CMAKE_CURRENT_BINARY_DIR}/buildfmu/binaries/${FMI_BINARIES_PLATFORM}"
	#COMMAND ${CMAKE_COMMAND} -E chdir "${CMAKE_CURRENT_BINARY_DIR}/buildfmu" ${CMAKE_COMMAND} -E tar "cfv" "${CMAKE_CURRENT_SOURCE_DIR}/lib/${PROJECT_NAME}.fmu" --format=zip "modelDescription.xml" "${CMAKE_CURRENT_BINARY_DIR}/buildfmu/binaries/${FMI_BINARIES_PLATFORM}")
	COMMAND ${CMAKE_COMMAND} -E chdir "${CMAKE_CURRENT_BINARY_DIR}/buildfmu" ${CMAKE_COMMAND} 
							 -E tar "cfv" "${FMU_OUTDIR}/${FMU_FILE_NAME}.fmu"
							 --format=zip "modelDescription.xml" 
						 	 "${CMAKE_CURRENT_BINARY_DIR}/buildfmu/binaries/${FMI_BINARIES_PLATFORM}")

add_custom_target(${PROJECT_NAME}_fmu
	ALL
	DEPENDS ${FMU_OUTDIR}/${FMU_FILE_NAME}.fmu)
