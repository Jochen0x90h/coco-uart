# Generate a test for a board
# TEST the test application, implemented in ${TEST}.cpp
# BOARD_LIB a library for a board containing SystemInit() and a linker script for embedded platforms
function(board_test TEST BOARD_LIB)
    # check if board library exists for the current platform
    if(TARGET ${BOARD_LIB})
        string(REGEX REPLACE ".*\\:" "" BOARD ${BOARD_LIB})
        set(NAME "${TEST}-${BOARD}")
        message("*** Test ${TEST} on board ${BOARD}")

        add_executable(${NAME}
            ${TEST}.cpp
        )
        target_include_directories(${NAME}
            PRIVATE
                ../
                ${BOARD}
        )
        target_link_libraries(${NAME}
            ${BOARD_LIB}
            ${PROJECT_NAME}
        )

        # generate hex file for flashing the target
        if(${CMAKE_CROSSCOMPILING})
            #message("*** Generate Hex for ${NAME} using ${CMAKE_OBJCOPY}")
            add_custom_command(TARGET ${NAME}
                POST_BUILD
                COMMAND ${CMAKE_OBJCOPY} -O ihex ${NAME} ${NAME}.hex
            )
        endif()
    endif()
endfunction()

board_test(UartTest coco-devboards::native)
board_test(UartTest coco-devboards::nrf52dongle)
board_test(UartTest coco-devboards::stm32f0discovery)
board_test(UartTest coco-devboards::nucleo-c031c6)
board_test(UartTest coco-devboards::nucleo-g0b1re)
board_test(UartTest coco-devboards::stm32f3348discovery)
board_test(UartTest coco-devboards::nucleo-g431rb)
board_test(UartTest coco-devboards::nucleo-g474re)
board_test(UartTest coco-devboards::nucleo-g491re)
board_test(UartTest coco-devboards::nucleo-h503rb)

board_test(UartEchoTest coco-devboards::native)
board_test(UartEchoTest coco-devboards::nrf52dongle)
board_test(UartEchoTest coco-devboards::stm32f0discovery)
board_test(UartEchoTest coco-devboards::stm32f3348discovery)
board_test(UartEchoTest coco-devboards::nucleo-g431rb)
board_test(UartEchoTest coco-devboards::nucleo-g474re)

board_test(UartWriteReadTest coco-devboards::native)
board_test(UartWriteReadTest coco-devboards::nucleo-g474re)

board_test(Rs485SendTest coco-devboards::stm32f0discovery)
board_test(Rs485SendTest coco-devboards::nucleo-g431rb)
board_test(Rs485SendTest coco-devboards::nucleo-g474re)

board_test(Rs485WriteReadTest coco-devboards::nucleo-g474re)

board_test(UartMonitorTest coco-devboards::native)
