# STM32 third-party notices

The CubeMX project identifies its firmware package as [STM32CubeF4 v1.28.3](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3). The retained driver sources keep their original copyright notices. See the [v1.28.3 package license matrix](https://github.com/STMicroelectronics/STM32CubeF4/blob/v1.28.3/LICENSE.md).

| Retained component | Pinned source | Local license |
|---|---|---|
| STM32F4 HAL | [`b6f0ed38`](https://github.com/STMicroelectronics/stm32f4xx_hal_driver/tree/b6f0ed3829f3829eb358a2e7417d80bba1a42db7) | [BSD-3-Clause](Drivers/STM32F4xx_HAL_Driver/LICENSE.md) |
| STM32F4 Nucleo BSP | [`84b99c76`](https://github.com/STMicroelectronics/stm32f4xx-nucleo-bsp/tree/84b99c762908ef56f711acf970ab13d4ec278df6) | [BSD-3-Clause](Drivers/BSP/STM32F4xx-Nucleo/LICENSE.md) |
| CMSIS Device F4 | [`3c77349c`](https://github.com/STMicroelectronics/cmsis_device_f4/tree/3c77349ce04c8af401454cc51f85ea9a50e34fc1) | [Apache-2.0](Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.md) |
| CMSIS Core and Include | [STM32CubeF4 v1.28.3 CMSIS tree](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3/Drivers/CMSIS) | [Apache-2.0](Drivers/CMSIS/LICENSE.txt) |

The original `LICENSE.txt` notices in the retained components are preserved. HAL, BSP, and CMSIS Core/Include source files match the pinned upstream Git blobs. This source snapshot also preserves 23 pre-existing CMSIS Device header variants rather than replacing them with upstream files; each variant carries a redistribution notice identifying the pinned reference. The other retained CMSIS Device source files match upstream. The production Makefile does not use the omitted CMSIS DSP, NN, DAP, Core_A, RTOS, RTOS2 or vendor documentation trees.
