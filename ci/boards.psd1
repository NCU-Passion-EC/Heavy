@{
    Boards = @(
        @{ Name = 'Gimbal'; Artifact = 'Gimbal'; Project = 'Gimbal/MDK-ARM/Gimbal.uvprojx'; Hex = 'Gimbal/MDK-ARM/Gimbal/*.hex' },
        @{ Name = 'Custom Controller'; Artifact = 'Custom-Controller'; Project = 'Custom Controller/MDK-ARM/Custom Controller.uvprojx'; Hex = 'Custom Controller/MDK-ARM/Custom Controller/*.hex' },
        @{ Name = 'Mechanical Arm'; Artifact = 'Mechanical-Arm'; Project = 'Mechanical Arm/MDK-ARM/Arm_Algorithm.uvprojx'; Hex = 'Mechanical Arm/MDK-ARM/Arm_Algorithm/*.hex' },
        @{ Name = 'Suspend Chassis'; Artifact = 'Suspend-Chassis'; Project = 'Suspend Chassis/MDK-ARM/Suspend_Chassis.uvprojx'; Hex = 'Suspend Chassis/MDK-ARM/Suspend_Chassis/*.hex' }
    )
}
