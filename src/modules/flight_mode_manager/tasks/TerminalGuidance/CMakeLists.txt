# 1. 먼저 라이브러리를 선언합니다. (컴파일러에게 타겟의 존재를 알림)
px4_add_library(FlightTaskTerminalGuidance
    FlightTaskTerminalGuidance.cpp
)

# 2. 그 다음에 해당 타겟이 참조할 디렉토리를 지정합니다.
target_include_directories(FlightTaskTerminalGuidance PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../FlightTask
)
