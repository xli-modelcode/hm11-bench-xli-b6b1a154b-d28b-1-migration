add_executable(test_response_buffer test_response_buffer.cpp)
target_link_libraries(test_response_buffer PRIVATE hm11)
add_test(NAME response_buffer COMMAND test_response_buffer)

add_executable(test_protocol test_protocol.cpp)
target_link_libraries(test_protocol PRIVATE hm11)
add_test(NAME protocol COMMAND test_protocol)

add_executable(test_driver test_driver.cpp)
target_link_libraries(test_driver PRIVATE hm11)
target_include_directories(test_driver PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME driver COMMAND test_driver)

add_executable(test_streaming test_streaming.cpp)
target_link_libraries(test_streaming PRIVATE hm11)
target_include_directories(test_streaming PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME streaming COMMAND test_streaming)
