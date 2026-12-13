# commkit-hal-stm32f4xx

This crate connects STM32F4 peripherals to [commkit](https://github.com/commkit-rs/commkit). `UartLink` sends and receives UART packets, `CanLink` handles Classic CAN, `DualCan` splits the shared filter banks between CAN1 and CAN2, and `Stm32f4Clock` supplies timing for the transports.
