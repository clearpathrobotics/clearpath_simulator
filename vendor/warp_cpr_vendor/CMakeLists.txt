# Software License Agreement (BSD)
#
# @author    Ahmed Hamouda <ahmed.hamouda@rockwellautomation.com>
# @copyright (c) 2026, Rockwell Automation Technologies, Inc., All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * Neither the name of Rockwell Automation Technologies nor the names of its contributors
#   may be used to endorse or promote products derived from this software
#   without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

cmake_minimum_required(VERSION 3.18)
project(warp_cpr_vendor LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
if(NOT CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
  message(FATAL_ERROR "The pinned wheel supports Linux x86_64 only")
endif()
set(UPSTREAM_NAME "warp_lang-1.19.0-py3-none-manylinux_2_28_x86_64.whl")
set(UPSTREAM_URL
  "https://files.pythonhosted.org/packages/17/e9/7da1fc1cd4b677477cc0d232351a9567dd69f45709da5600a91961e36eeb/${UPSTREAM_NAME}")
set(UPSTREAM_SHA256 "c797f5f4aa9925f676e20dd28e5416fee794499f3f3c0a5b66f2d4dfc2de9e32")
set(UPSTREAM_FILE "${CMAKE_CURRENT_BINARY_DIR}/download/${UPSTREAM_NAME}")
set(EXTRACT_DIR "${CMAKE_CURRENT_BINARY_DIR}/upstream")

file(DOWNLOAD "${UPSTREAM_URL}" "${UPSTREAM_FILE}"
  EXPECTED_HASH SHA256=${UPSTREAM_SHA256}
  TLS_VERIFY ON
  STATUS DOWNLOAD_STATUS)
list(GET DOWNLOAD_STATUS 0 DOWNLOAD_RESULT)
if(NOT DOWNLOAD_RESULT EQUAL 0)
  list(GET DOWNLOAD_STATUS 1 DOWNLOAD_MESSAGE)
  message(FATAL_ERROR "Failed to download ${UPSTREAM_URL}: ${DOWNLOAD_MESSAGE}")
endif()

# Re-extract on every configure so a version bump never mixes old and new files
file(REMOVE_RECURSE "${EXTRACT_DIR}")
file(ARCHIVE_EXTRACT INPUT "${UPSTREAM_FILE}" DESTINATION "${EXTRACT_DIR}")

ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(DIRECTORY
  "${EXTRACT_DIR}/warp"
  "${EXTRACT_DIR}/warp_lang-1.19.0.dist-info"
  DESTINATION "${PYTHON_INSTALL_DIR}")
install(FILES README.md DESTINATION "share/${PROJECT_NAME}")

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  # ament_copyright does not recognize the BSD header used across this repository
  set(ament_cmake_copyright_FOUND TRUE)
  ament_add_pytest_test(test_warp_devices test/test_warp_devices.py)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
