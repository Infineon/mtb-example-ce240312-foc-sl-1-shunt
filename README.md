# PSOC&trade; Control MCU: PMSM FOC SL with 1-shunt


This code example demonstrates sensorless 1-shunt Field-Oriented Control (FOC) for a Permanent Magnet Synchronous Motor (PMSM) using Infineon’s PSOC&trade; Control C3 MCU.
[View this README on GitHub.](https://github.com/Infineon/mtb-example-ce240312-foc-sl-1-shunt)

[Provide feedback on this code example.](https://yourvoice.infineon.com/jfe/form/SV_1NTns53sK2yiljn?Q_EED=eyJVbmlxdWUgRG9jIElkIjoiQ0UyNDAzMTIiLCJTcGVjIE51bWJlciI6IjAwMi00MDMxMiIsIkRvYyBUaXRsZSI6IlBTT0MmdHJhZGU7IENvbnRyb2wgTUNVOiBQTVNNIEZPQyBTTCB3aXRoIDEtc2h1bnQiLCJyaWQiOiJhYmhpc2hlay5wcmFzaGFudEBpbmZpbmVvbi5jb20iLCJEb2MgdmVyc2lvbiI6IjIuMy4wIiwiRG9jIExhbmd1YWdlIjoiRW5nbGlzaCIsIkRvYyBEaXZpc2lvbiI6Ik1DRCIsIkRvYyBCVSI6IklDVyIsIkRvYyBGYW1pbHkiOiJQU09DIn0=)


## Requirements

- [ModusToolbox&trade;](https://www.infineon.com/modustoolbox) v3.9 or later
- ModusToolbox&trade; Edge Protect Security Suite (required for `KIT_PSC3M6_CC2`)
- ModusToolbox&trade; Motor Suite GUI: 2.12.0 or later
- Board support package (BSP) minimum required version:
  - KIT_PSC3M5_CC2: 1.0.3
  - KIT_PSC3M5_2GO: 2.0.1
  - KIT_PSC3M6_CC2: 1.0.0 
- Programming language: C
- Associated parts: All [PSOC&trade; Control C3 MCUs](https://www.infineon.com/products/microcontroller/32-bit-psoc-arm-cortex/32-bit-psoc-control-arm-cortex-m33-mcu)
- Motor Control Library: v3.3.0

## Supported toolchains (make variable 'TOOLCHAIN')

- GNU Arm&reg; Embedded Compiler v14.2.1 (`GCC_ARM`) – Default value of `TOOLCHAIN`
- IAR C/C++ Compiler v9.70.4 (`IAR`)


## Supported kits (make variable 'TARGET')

- [KIT_PSC3M5_CC2 Motor Control Card](https://www.infineon.com/evaluation-board/KIT-PSC3M5-CC2) (`KIT_PSC3M5_CC2`) – Default value of `TARGET`
- [KIT_PSC3M5_2GO Compact Motor Control Kit](https://www.infineon.com/evaluation-board/KIT-PSC3M5-2GO) (`KIT_PSC3M5_2GO`)
- [KIT_PSC3M6_CC2 Motor Control Card](https://www.infineon.com/evaluation-board/KIT-PSC3M6-CC2) (`KIT_PSC3M6_CC2`)

## Hardware setup

Refer to the respective kit quick start guide for the hardware setup information.

- [KIT_PSC3M5_MC1 PSOC&trade; Control C3M5 Complete System Motor Control Kit](https://www.infineon.com/evaluation-board/KIT-PSC3M5-MC1) (`KIT_PSC3M5_MC1`)
- [KIT_PSC3M5_2GO Compact Motor Control Kit](https://www.infineon.com/evaluation-board/KIT-PSC3M5-2GO) (`KIT_PSC3M5_2GO`)
- [KIT_PSC3M6_MC1 PSOC&trade; Control C3M6 Complete System Motor Control Kit](https://www.infineon.com/evaluation-board/KIT-PSC3M6-MC1) (`KIT_PSC3M6_MC1`)

## Software setup

See the [ModusToolbox&trade; tools package installation guide](https://www.infineon.com/ModusToolboxInstallguide) for information about installing and configuring the tools package.

Install ModusToolbox&trade; Motor Suite GUI from the **Additional packages** in ModusToolbox&trade; Setup, or install the latest version from the [Infineon Developer Center](https://www.infineon.com/idc).
## Using the code example


### Create the project

The ModusToolbox&trade; tools package provides the Project Creator as both a GUI tool and a command line tool.

<details><summary><b>Use Project Creator GUI</b></summary>

1. Open the Project Creator GUI tool.

   There are several ways to do this, including launching it from the dashboard or from inside the Eclipse IDE. For more details, see the [Project Creator user guide](https://www.infineon.com/ModusToolboxProjectCreator) (locally available at *{ModusToolbox&trade; install directory}/tools_{version}/project-creator/docs/project-creator.pdf*).

2. On the **Choose Board Support Package (BSP)** page, select a kit supported by this code example. See [Supported kits](#supported-kits-make-variable-target).

   > **Note:** To use this code example for a kit not listed here, you may need to update the source files. If the kit does not have the required resources, the application may not work.

3. On the **Select Application** page:

   a. Select the **Applications(s) Root Path** and the **Target IDE**.

   > **Note:** Depending on how you open the Project Creator tool, these fields may be pre-selected for you.

   b.	Select this code example from the list by enabling its check box.

   > **Note:** You can narrow the list of displayed examples by typing in the filter box.

   c. (Optional) Change the suggested **New Application Name** and **New BSP Name**.

   d. Click **Create** to complete the application creation process.

</details>

<details><summary><b>Use Project Creator CLI</b></summary>

The 'project-creator-cli' tool can be used to create applications from a CLI terminal or from within batch files or shell scripts. This tool is available in the *{ModusToolbox&trade; install directory}/tools_{version}/project-creator/* directory.

Use a CLI terminal to invoke the 'project-creator-cli' tool. On Windows, use the command-line 'modus-shell' program provided in the ModusToolbox&trade; installation instead of a standard Windows command-line application. This shell provides access to all ModusToolbox&trade; tools. You can access it by typing "modus-shell" in the search box in the Windows menu. In Linux and macOS, you can use any terminal application.

The following example clones the "[Motor Control PMSM FOC SL with 1-shunt](https://github.com/Infineon/mtb-example-ce240312-foc-sl-1-shunt)" application with the desired name "PmsmFocSL1Shunt" configured for the *KIT_PSC3M5_CC2* BSP into the specified working directory, *C:/mtb_projects*:

   ```
   project-creator-cli --board-id KIT_PSC3M5_CC2 --app-id mtb-example-ce240312-foc-sl-1-shunt --user-app-name PmsmFocSL1Shunt --target-dir "C:/mtb_projects"
   ```

The 'project-creator-cli' tool has the following arguments:

Argument | Description | Required/optional
---------|-------------|-----------
`--board-id` | Defined in the <id> field of the [BSP](https://github.com/Infineon?q=bsp-manifest&type=&language=&sort=) manifest | Required
`--app-id`   | Defined in the <id> field of the [CE](https://github.com/Infineon?q=ce-manifest&type=&language=&sort=) manifest | Required
`--target-dir`| Specify the directory in which the application is to be created if you prefer not to use the default current working directory | Optional
`--user-app-name`| Specify the name of the application if you prefer to have a name other than the example's default name | Optional

<br>

> **Note:** The project-creator-cli tool uses the `git clone` and `make getlibs` commands to fetch the repository and import the required libraries. For details, see the "Project creator tools" section of the [ModusToolbox&trade; tools package user guide](https://www.infineon.com/ModusToolboxUserGuide) (locally available at {ModusToolbox&trade; install directory}/docs_{version}/mtb_user_guide.pdf).

</details>


### Open the project

After the project has been created, you can open it in your preferred development environment.


<details><summary><b>Eclipse IDE</b></summary>

If you opened the Project Creator tool from the included Eclipse IDE, the project will open in Eclipse automatically.

For more details, see the [Eclipse IDE for ModusToolbox&trade; user guide](https://www.infineon.com/MTBEclipseIDEUserGuide) (locally available at *{ModusToolbox&trade; install directory}/docs_{version}/mt_ide_user_guide.pdf*).

</details>


<details><summary><b>Visual Studio (VS) Code</b></summary>

Launch VS Code manually, and then open the generated *{project-name}.code-workspace* file located in the project directory.

For more details, see the [Visual Studio Code for ModusToolbox&trade; user guide](https://www.infineon.com/MTBVSCodeUserGuide) (locally available at *{ModusToolbox&trade; install directory}/docs_{version}/mt_vscode_user_guide.pdf*).

</details>


<details><summary><b>Arm&reg; Keil&reg; µVision&reg;</b></summary>

Double-click the generated *{project-name}.cprj* file to launch the Keil&reg; µVision&reg; IDE.

For more details, see the [Arm&reg; Keil&reg; µVision&reg; for ModusToolbox&trade; user guide](https://www.infineon.com/MTBuVisionUserGuide) (locally available at *{ModusToolbox&trade; install directory}/docs_{version}/mt_uvision_user_guide.pdf*).

</details>


<details><summary><b>IAR Embedded Workbench</b></summary>

Open IAR Embedded Workbench manually, and create a new project. Then select the generated *{project-name}.ipcf* file located in the project directory.

For more details, see the [IAR Embedded Workbench for ModusToolbox&trade; user guide](https://www.infineon.com/MTBIARUserGuide) (locally available at *{ModusToolbox&trade; install directory}/docs_{version}/mt_iar_user_guide.pdf*).

</details>


<details><summary><b>Command line</b></summary>

If you prefer to use the CLI, open the appropriate terminal, and navigate to the project directory. On Windows, use the command-line 'modus-shell' program; on Linux and macOS, you can use any terminal application. From there, you can run various `make` commands.

For more details, see the [ModusToolbox&trade; tools package user guide](https://www.infineon.com/ModusToolboxUserGuide) (locally available at *{ModusToolbox&trade; install directory}/docs_{version}/mtb_user_guide.pdf*).

</details>


## Operation

1. Connect the kit per [Hardware setup](#hardware-setup) section

2. Program the board using one of the following:

   <details><summary><b>Using Eclipse IDE</b></summary>

      1. Select the application project in the Project Explorer

      2. In the **Quick Panel**, scroll down, and click **\<Application Name> Program (JLink)**
   </details>


   <details><summary><b>In other IDEs</b></summary>

   Follow the instructions in your preferred IDE.
	
   </details>
   

   <details><summary><b>Using CLI</b></summary>

     From the terminal, execute the `make program` command to build and program the application using the default toolchain to the default target. The default toolchain is specified in the application's Makefile but you can override this value manually:
      ```
      make program TOOLCHAIN=<toolchain>
      ```

      Example:
      ```
      make program TOOLCHAIN=GCC_ARM
      ```
   </details>

3. After programming, the application starts automatically

4. Rotate the potentiometer to control the motor speed

   - Press the user button to reverse the motor direction
   - Yellow LED shows the motor direction; red LED indicates a fault


### ModusToolbox&trade; Motor Suite

1. Launch ModusToolbox&trade; Motor Suite from the **Quick Panel** of the ModusToolbox&trade; IDE. Select the kit in use and **RFO**, and then click **New Project**

   **Figure 1. Getting started**

   ![](images/open-new-project.png)

2. In the **Configurator** view, confirm that the connection indicator at the bottom is green. Click **Flash Firmware** to program the firmware, if required

   **Figure 2. Configurator**

   ![](images/gui-configurator-view.png)

3. Click **Test Bench** to control and monitor the motor. Turn off **Potentiometer Control** to set the speed with the **Target Set** slider

   **Figure 3. Test Bench**

   ![](images/gui-test-bench-view.png)

4. Open the **Oscilloscope** to monitor firmware variables

   **Figure 4. Oscilloscope**

   ![](images/oscilloscope.png)

For more details, see the kit quick start guide and the Motor Suite guide in [Related resources](#related-resources).
## Debugging

You can debug the example to step through the code.


<details><summary><b>In Eclipse IDE</b></summary>

Use the **\<Application Name> Debug (JLink)** configuration in the **Quick Panel**. For details, see the "Program and debug" section in the [Eclipse IDE for ModusToolbox&trade; user guide](https://www.infineon.com/MTBEclipseIDEUserGuide).


</details>


<details><summary><b>In other IDEs</b></summary>

Follow the instructions in your preferred IDE.

</details>


## Design and implementation

This code example uses PSOC&trade; Control C3 MCU resources and the Infineon motor control library (middleware asset). Peripherals are configured with the ModusToolbox&trade; Device Configurator.


## Related resources

Resources  | Links
-----------|----------------------------------
Application notes  | [AN238329](https://www.infineon.com/assets/row/public/documents/30/42/infineon-an238329-getting-started-psoc-control-c3-modustoolbox-applicationnotes-en.pdf?fileId=8ac78c8c92bcf0b0019393f072d813b5) – Getting started with PSOC&trade; Control C3 MCU on ModusToolbox&trade; software <br> [AN239646](https://www.infineon.com/assets/row/public/documents/30/42/infineon-an239646-pmsm-foc-psoc-control-c3-mcu-applicationnotes-en.pdf?fileId=8ac78c8c93956f5001939d61c8af4b9a) – PMSM FOC using PSOC&trade; Control C3 MCU <br> [AN239969](https://www.infineon.com/assets/row/public/documents/30/42/infineon-an239969-adc-motor-control-psoccontrol-c3-applicationnotes-en.pdf?fileId=8ac78c8c92bcf0b0019345d54f0e30c1) – How to use ADC features of PSOC&trade; Control C3 MCU for motor control
Code examples  | [Using ModusToolbox&trade;](https://github.com/Infineon/Code-Examples-for-ModusToolbox-Software) on GitHub
Device documentation |  [PSOC&trade; Control C3 MCU datasheets](https://www.infineon.com/products/microcontroller/32-bit-psoc-arm-cortex/32-bit-psoc-control-arm-cortex-m33-mcu#documents) <br> [PSOC&trade; Control C3 MCU reference manuals](https://www.infineon.com/products/microcontroller/32-bit-psoc-arm-cortex/32-bit-psoc-control-arm-cortex-m33-mcu#documents)
Development kits | Select your kits from the [Evaluation board finder](https://www.infineon.com/cms/en/design-support/finder-selection-tools/product-finder/evaluation-board)
Kit guides | [KIT_PSC3M5_CC2 quick start guide](https://www.infineon.com/assets/row/public/documents/30/44/infineon-kit-psc3m5-cc2-qsg-usermanual-en.pdf) <br> [KIT_PSC3M5_MC1 user guide](https://www.infineon.com/assets/row/public/documents/30/44/infineon-kit-psc3m5-mc1-ug-usermanual-en.pdf) <br> [KIT_PSC3M5_2GO](https://www.infineon.com/evaluation-board/KIT-PSC3M5-2GO) <br> [KIT_PSC3M6_CC2 user guide](https://www.infineon.com/assets/row/public/documents/non-assigned/44/infineon-kit-psc3m6-cc2-user-guide-usermanual-en.pdf) <br> [KIT_PSC3M6_MC1](https://www.infineon.com/evaluation-board/KIT-PSC3M6-MC1)
Motor Suite | [ModusToolbox&trade; Motor Suite and motor control library tuning guide](https://www.infineon.com/assets/row/public/documents/30/44/infineon-modustoolbox-motor-suite-motor-control-library-tuning-guide-usermanual-en.pdf)
Libraries on GitHub  | [motor-ctrl-lib](https://github.com/Infineon/motor-ctrl-lib) &ndash; Motor control library <br> [mtb-pdl-cat1](https://github.com/Infineon/mtb-pdl-cat1) – Peripheral Driver Library (PDL) <br> [mtb-hal-cat1](https://github.com/Infineon/mtb-hal-cat1) – Hardware Abstraction Layer (HAL) library (XMC7200 only) <br> [retarget-io](https://github.com/Infineon/retarget-io) – Utility library to retarget STDIO messages to a UART port
Tools  | [ModusToolbox&trade;](https://www.infineon.com/modustoolbox) – ModusToolbox&trade; software is a collection of easy-to-use libraries and tools enabling rapid development with Infineon MCUs for applications ranging from wireless and cloud-connected systems, edge AI/ML, embedded sense and control, to wired USB connectivity using PSOC&trade; Industrial/IoT MCUs, AIROC&trade; Wi-Fi and Bluetooth&reg; connectivity devices, XMC&trade; Industrial MCUs, and EZ-USB&trade;/EZ-PD&trade; wired connectivity controllers. ModusToolbox&trade; incorporates a comprehensive set of BSPs, HAL, libraries, configuration tools, and provides support for industry-standard IDEs to fast-track your embedded application development

<br>


## Other resources

Infineon provides a wealth of data at [www.infineon.com](https://www.infineon.com) to help you select the right device, and quickly and effectively integrate it into your design.


## Document history

Document title: *CE240312 – PSOC&trade; Control MCU: PMSM FOC SL with 1-shunt*

 Version | Description of change
 ------- | ---------------------
 1.0.0   | New code example
 2.0.0   | Updated for motor-ctrl-lib 3.0.0
 2.0.1   | Updated for motor-ctrl-lib 3.1.0
 2.1.0   | Updated as per motor-ctrl-lib 3.2.0, enabled "KIT_PSC3M5_2GO" to demonstrate Pseudo differential
 2.2.0   | Updated as per motor-ctrl-lib 3.3.0
 2.3.0   | Added "KIT_PSC3M6_CC2" support
<br>


All referenced product or service names and trademarks are the property of their respective owners.

The Bluetooth&reg; word mark and logos are registered trademarks owned by Bluetooth SIG, Inc., and any use of such marks by Infineon is under license.

PSOC&trade;, formerly known as PSoC&trade;, is a trademark of Infineon Technologies. Any references to PSoC&trade; in this document or others shall be deemed to refer to PSOC&trade;.

---------------------------------------------------------

(c) 2026, Infineon Technologies AG, or an affiliate of Infineon Technologies AG. All rights reserved.
This software, associated documentation and materials ("Software") is owned by Infineon Technologies AG or one of its affiliates ("Infineon") and is protected by and subject to worldwide patent protection, worldwide copyright laws, and international treaty provisions. Therefore, you may use this Software only as provided in the license agreement accompanying the software package from which you obtained this Software. If no license agreement applies, then any use, reproduction, modification, translation, or compilation of this Software is prohibited without the express written permission of Infineon.
<br>
Disclaimer: UNLESS OTHERWISE EXPRESSLY AGREED WITH INFINEON, THIS SOFTWARE IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING, BUT NOT LIMITED TO, ALL WARRANTIES OF NON-INFRINGEMENT OF THIRD-PARTY RIGHTS AND IMPLIED WARRANTIES SUCH AS WARRANTIES OF FITNESS FOR A SPECIFIC USE/PURPOSE OR MERCHANTABILITY. Infineon reserves the right to make changes to the Software without notice. You are responsible for properly designing, programming, and testing the functionality and safety of your intended application of the Software, as well as complying with any legal requirements related to its use. Infineon does not guarantee that the Software will be free from intrusion, data theft or loss, or other breaches (“Security Breaches”), and Infineon shall have no liability arising out of any Security Breaches. Unless otherwise explicitly approved by Infineon, the Software may not be used in any application where a failure of the Product or any consequences of the use thereof can reasonably be expected to result in personal injury.
