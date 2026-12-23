#requires -Version 5.1

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
[System.Windows.Forms.Application]::EnableVisualStyles()

$script:port = $null
$script:sequence = 0
$script:rxBuffer = New-Object 'System.Collections.Generic.List[byte]'
$script:pressed = @{
    W = $false; A = $false; S = $false; D = $false; Space = $false
    D1 = $false; D2 = $false; D3 = $false; D4 = $false; D5 = $false; D6 = $false
    NumPad1 = $false; NumPad2 = $false; NumPad3 = $false
    NumPad4 = $false; NumPad5 = $false; NumPad6 = $false
}
$script:currentYaw = 0.0
$script:currentLeftRpm = 0.0
$script:currentRightRpm = 0.0
$script:targetYaw = 0.0
$script:hasTelemetry = $false
$script:headingInitialized = $false
$script:lastTelemetryAt = [DateTime]::MinValue
$script:controllerStatus = 0
$script:grabEventSent = $false
$script:servoAngles = @(90, 90, 90)
$script:lastServoKeyAt = [DateTime]::MinValue
$script:servoStepDeg = 2
$script:servoRepeatIntervalMs = 100
$script:pendingServoCommands = @()

function Get-Crc16Modbus {
    param(
        [byte[]]$Data,
        [int]$Offset,
        [int]$Count
    )

    $crc = 0xFFFF
    for ($i = $Offset; $i -lt ($Offset + $Count); $i++) {
        $crc = $crc -bxor [int]$Data[$i]
        for ($bit = 0; $bit -lt 8; $bit++) {
            if (($crc -band 1) -ne 0) {
                $crc = ($crc -shr 1) -bxor 0xA001
            } else {
                $crc = $crc -shr 1
            }
            $crc = $crc -band 0xFFFF
        }
    }

    return $crc
}

function New-ControlFrame {
    param(
        [byte]$Action = 1,
        [int]$SpeedRpm = 0,
        [double]$HeadingDeg = 0,
        [object[]]$ServoCommands = @(),
        [bool]$IncludeMotionAction = $true,
        [bool]$ForceStop = $false
    )

    $slots = New-Object 'System.Collections.Generic.List[object]'
    if (-not $ForceStop -and $IncludeMotionAction) {
        $headingValue = [int][Math]::Round(
            $HeadingDeg * 10.0,
            [MidpointRounding]::AwayFromZero
        )
        $slots.Add(@{ Act = $Action; A = $SpeedRpm; B = $headingValue })
    }

    if (-not $ForceStop) {
        foreach ($servo in $ServoCommands) {
            $servoId = [int]$servo.Id
            if ($servoId -lt 1 -or $servoId -gt 3) {
                throw "Invalid servo id: $servoId"
            }
            if ($slots.Count -ge 3) {
                throw 'A control frame can contain at most three actions.'
            }
            $angle = [int]$servo.Angle
            # No angle limit here: the firmware keeps the pulse inside 500..2500 us.
            if ($angle -lt 0) { $angle = 0 }
            $slots.Add(@{
                Act = [byte](15 + $servoId)
                A = $angle * 10
                B = 0
            })
        }
    }

    if (-not $ForceStop -and $slots.Count -eq 0) {
        throw 'A control frame must contain an action unless it is an emergency stop.'
    }

    $frame = New-Object byte[] 30
    $frame[0] = 0xAA
    $frame[1] = 0x55
    $frame[2] = 22
    $frame[3] = 0x01
    $script:sequence = ($script:sequence + 1) -band 0xFF
    $frame[4] = [byte]$script:sequence
    $frame[5] = if ($ForceStop) { 1 } else { 0 }
    $frame[6] = [byte]$slots.Count
    $frame[7] = 0

    for ($i = 0; $i -lt $slots.Count; $i++) {
        $slot = $slots[$i]
        $offset = 8 + $i * 6
        $a = [int]$slot.A -band 0xFFFF
        $b = [int]$slot.B -band 0xFFFF
        $frame[$offset] = [byte]$slot.Act
        $frame[$offset + 1] = 0
        $frame[$offset + 2] = [byte](($a -shr 8) -band 0xFF)
        $frame[$offset + 3] = [byte]($a -band 0xFF)
        $frame[$offset + 4] = [byte](($b -shr 8) -band 0xFF)
        $frame[$offset + 5] = [byte]($b -band 0xFF)
    }

    $crc = Get-Crc16Modbus -Data $frame -Offset 2 -Count 24
    $frame[26] = [byte]($crc -band 0xFF)
    $frame[27] = [byte](($crc -shr 8) -band 0xFF)
    $frame[28] = 0x0D
    $frame[29] = 0x0A
    return ,$frame
}

function Read-Telemetry {
    if ($null -eq $script:port -or -not $script:port.IsOpen) {
        return
    }

    $available = $script:port.BytesToRead
    if ($available -gt 0) {
        $bytes = New-Object byte[] $available
        $read = $script:port.Read($bytes, 0, $available)
        for ($i = 0; $i -lt $read; $i++) {
            $script:rxBuffer.Add($bytes[$i])
        }
    }

    while ($script:rxBuffer.Count -ge 2) {
        if ($script:rxBuffer[0] -ne 0xAA -or $script:rxBuffer[1] -ne 0x55) {
            $script:rxBuffer.RemoveAt(0)
            continue
        }

        if ($script:rxBuffer.Count -lt 4) {
            return
        }

        if ($script:rxBuffer[2] -ne 20 -or $script:rxBuffer[3] -ne 0x82) {
            $script:rxBuffer.RemoveAt(0)
            continue
        }

        if ($script:rxBuffer.Count -lt 28) {
            return
        }

        $frame = $script:rxBuffer.GetRange(0, 28).ToArray()
        $crc = Get-Crc16Modbus -Data $frame -Offset 2 -Count 22
        $receivedCrc = [int]$frame[24] -bor ([int]$frame[25] -shl 8)
        if ($frame[26] -ne 0x0D -or $frame[27] -ne 0x0A -or $crc -ne $receivedCrc) {
            $script:rxBuffer.RemoveAt(0)
            continue
        }

        $yawRaw = ([int]$frame[16] -shl 8) -bor [int]$frame[17]
        if ($yawRaw -ge 0x8000) {
            $yawRaw -= 0x10000
        }
        $script:currentYaw = $yawRaw / 10.0
        $leftRaw = ([int]$frame[18] -shl 8) -bor [int]$frame[19]
        if ($leftRaw -ge 0x8000) {
            $leftRaw -= 0x10000
        }
        $rightRaw = ([int]$frame[20] -shl 8) -bor [int]$frame[21]
        if ($rightRaw -ge 0x8000) {
            $rightRaw -= 0x10000
        }
        $script:currentLeftRpm = $leftRaw / 10.0
        $script:currentRightRpm = $rightRaw / 10.0
        $script:controllerStatus = [int]$frame[23]
        $script:hasTelemetry = $true
        $script:lastTelemetryAt = [DateTime]::UtcNow
        $script:rxBuffer.RemoveRange(0, 28)
    }
}

function Stop-Control {
    foreach ($key in @(
        'W', 'A', 'S', 'D', 'Space',
        'D1', 'D2', 'D3', 'D4', 'D5', 'D6',
        'NumPad1', 'NumPad2', 'NumPad3',
        'NumPad4', 'NumPad5', 'NumPad6'
    )) {
        $script:pressed[$key] = $false
    }
}

function Get-ServoKeyCommands {
    if (($script:controllerStatus -band 0x08) -eq 0) {
        return
    }

    $now = [DateTime]::UtcNow
    if (($now - $script:lastServoKeyAt).TotalMilliseconds -lt
        $script:servoRepeatIntervalMs) {
        return ,@()
    }

    $keyPairs = @(
        @{ Id = 1; Down = 'D1'; DownAlt = 'NumPad1'; Up = 'D2'; UpAlt = 'NumPad2' },
        @{ Id = 2; Down = 'D3'; DownAlt = 'NumPad3'; Up = 'D4'; UpAlt = 'NumPad4' },
        @{ Id = 3; Down = 'D5'; DownAlt = 'NumPad5'; Up = 'D6'; UpAlt = 'NumPad6' }
    )
    $commands = New-Object 'System.Collections.Generic.List[object]'
    foreach ($pair in $keyPairs) {
        $decrease = $script:pressed[$pair.Down] -or $script:pressed[$pair.DownAlt]
        $increase = $script:pressed[$pair.Up] -or $script:pressed[$pair.UpAlt]
        if ($decrease -eq $increase) {
            continue
        }

        $index = [int]$pair.Id - 1
        $step = if ($increase) { $script:servoStepDeg } else { -$script:servoStepDeg }
        $minimumAngle = 0
        $maximumAngle = 270
        $angle = [Math]::Max(
            $minimumAngle,
            [Math]::Min($maximumAngle, $script:servoAngles[$index] + $step)
        )
        if ($angle -ne $script:servoAngles[$index]) {
            $script:servoAngles[$index] = $angle
            [void]$commands.Add(@{ Id = $pair.Id; Angle = $angle })
        }
    }

    if ($commands.Count -gt 0) {
        $script:lastServoKeyAt = $now
    }
    return $commands.ToArray()
}

$form = New-Object System.Windows.Forms.Form
$form.Text = 'VLink 小车键盘遥控'
$form.StartPosition = 'CenterScreen'
$form.ClientSize = New-Object System.Drawing.Size(500, 465)
$form.FormBorderStyle = 'FixedDialog'
$form.MaximizeBox = $false
$form.KeyPreview = $true

$portLabel = New-Object System.Windows.Forms.Label
$portLabel.Text = 'COM 口'
$portLabel.Location = New-Object System.Drawing.Point(18, 20)
$portLabel.Size = New-Object System.Drawing.Size(55, 24)
$form.Controls.Add($portLabel)

$portCombo = New-Object System.Windows.Forms.ComboBox
$portCombo.DropDownStyle = 'DropDownList'
$portCombo.Location = New-Object System.Drawing.Point(76, 17)
$portCombo.Size = New-Object System.Drawing.Size(105, 26)
$form.Controls.Add($portCombo)

$refreshButton = New-Object System.Windows.Forms.Button
$refreshButton.Text = '刷新'
$refreshButton.Location = New-Object System.Drawing.Point(190, 16)
$refreshButton.Size = New-Object System.Drawing.Size(65, 28)
$form.Controls.Add($refreshButton)

$connectButton = New-Object System.Windows.Forms.Button
$connectButton.Text = '连接'
$connectButton.Location = New-Object System.Drawing.Point(265, 16)
$connectButton.Size = New-Object System.Drawing.Size(80, 28)
$form.Controls.Add($connectButton)

$statusLabel = New-Object System.Windows.Forms.Label
$statusLabel.Text = '未连接。请先选 VLink AP 对应的 COM 口。'
$statusLabel.Location = New-Object System.Drawing.Point(18, 58)
$statusLabel.Size = New-Object System.Drawing.Size(455, 30)
$form.Controls.Add($statusLabel)

$speedLabel = New-Object System.Windows.Forms.Label
$speedLabel.Text = '速度上限 RPM'
$speedLabel.Location = New-Object System.Drawing.Point(18, 105)
$speedLabel.Size = New-Object System.Drawing.Size(115, 24)
$form.Controls.Add($speedLabel)

$speedInput = New-Object System.Windows.Forms.NumericUpDown
$speedInput.Minimum = 10
$speedInput.Maximum = 200
$speedInput.Value = 100
$speedInput.Increment = 10
$speedInput.Location = New-Object System.Drawing.Point(135, 102)
$speedInput.Size = New-Object System.Drawing.Size(75, 26)
$form.Controls.Add($speedInput)

$turnLabel = New-Object System.Windows.Forms.Label
$turnLabel.Text = '转向速度 °/秒'
$turnLabel.Location = New-Object System.Drawing.Point(230, 105)
$turnLabel.Size = New-Object System.Drawing.Size(115, 24)
$form.Controls.Add($turnLabel)

$turnInput = New-Object System.Windows.Forms.NumericUpDown
$turnInput.Minimum = 10
$turnInput.Maximum = 180
$turnInput.Value = 30
$turnInput.Increment = 10
$turnInput.Location = New-Object System.Drawing.Point(345, 102)
$turnInput.Size = New-Object System.Drawing.Size(75, 26)
$form.Controls.Add($turnInput)

$invertCheck = New-Object System.Windows.Forms.CheckBox
$invertCheck.Text = '反转 A/D 转向'
$invertCheck.Location = New-Object System.Drawing.Point(18, 145)
$invertCheck.Size = New-Object System.Drawing.Size(150, 25)
$form.Controls.Add($invertCheck)

$velModeCheck = New-Object System.Windows.Forms.CheckBox
$velModeCheck.Text = '速度模式(v,ω)'
$velModeCheck.Location = New-Object System.Drawing.Point(185, 145)
$velModeCheck.Size = New-Object System.Drawing.Size(130, 25)
$form.Controls.Add($velModeCheck)

$controlLabel = New-Object System.Windows.Forms.Label
$controlLabel.Text = "W/S 前进后退，A/D 转向，空格急停；方向反了可勾选反转。`r`n1/2、3/4、5/6 分别控制舵机1/2/3（奇数减、偶数加2°；按住每100ms调整）。"
$controlLabel.Location = New-Object System.Drawing.Point(18, 180)
$controlLabel.Size = New-Object System.Drawing.Size(455, 58)
$form.Controls.Add($controlLabel)

$leftServoLabel = New-Object System.Windows.Forms.Label
$leftServoLabel.Text = '左舵机角度'
$leftServoLabel.Location = New-Object System.Drawing.Point(18, 245)
$leftServoLabel.Size = New-Object System.Drawing.Size(115, 24)
$form.Controls.Add($leftServoLabel)

$leftServoInput = New-Object System.Windows.Forms.NumericUpDown
$leftServoInput.Minimum = 0
$leftServoInput.Maximum = 270
$leftServoInput.Value = 90
$leftServoInput.Increment = 5
$leftServoInput.Location = New-Object System.Drawing.Point(135, 242)
$leftServoInput.Size = New-Object System.Drawing.Size(75, 26)
$form.Controls.Add($leftServoInput)

$leftServoSendButton = New-Object System.Windows.Forms.Button
$leftServoSendButton.Text = '发送角度'
$leftServoSendButton.Location = New-Object System.Drawing.Point(225, 241)
$leftServoSendButton.Size = New-Object System.Drawing.Size(85, 28)
$form.Controls.Add($leftServoSendButton)

$leftServoStatusLabel = New-Object System.Windows.Forms.Label
$leftServoStatusLabel.Text = '未发送'
$leftServoStatusLabel.Location = New-Object System.Drawing.Point(325, 245)
$leftServoStatusLabel.Size = New-Object System.Drawing.Size(150, 24)
$form.Controls.Add($leftServoStatusLabel)

$rightServoLabel = New-Object System.Windows.Forms.Label
$rightServoLabel.Text = '右舵机角度'
$rightServoLabel.Location = New-Object System.Drawing.Point(18, 280)
$rightServoLabel.Size = New-Object System.Drawing.Size(115, 24)
$form.Controls.Add($rightServoLabel)

$rightServoInput = New-Object System.Windows.Forms.NumericUpDown
$rightServoInput.Minimum = 0
$rightServoInput.Maximum = 270
$rightServoInput.Value = 90
$rightServoInput.Increment = 5
$rightServoInput.Location = New-Object System.Drawing.Point(135, 277)
$rightServoInput.Size = New-Object System.Drawing.Size(75, 26)
$form.Controls.Add($rightServoInput)

$rightServoSendButton = New-Object System.Windows.Forms.Button
$rightServoSendButton.Text = '发送角度'
$rightServoSendButton.Location = New-Object System.Drawing.Point(225, 276)
$rightServoSendButton.Size = New-Object System.Drawing.Size(85, 28)
$form.Controls.Add($rightServoSendButton)

$rightServoStatusLabel = New-Object System.Windows.Forms.Label
$rightServoStatusLabel.Text = '未发送'
$rightServoStatusLabel.Location = New-Object System.Drawing.Point(325, 280)
$rightServoStatusLabel.Size = New-Object System.Drawing.Size(150, 24)
$form.Controls.Add($rightServoStatusLabel)

$servoLabel = New-Object System.Windows.Forms.Label
$servoLabel.Text = '中间舵机角度'
$servoLabel.Location = New-Object System.Drawing.Point(18, 315)
$servoLabel.Size = New-Object System.Drawing.Size(115, 24)
$form.Controls.Add($servoLabel)

$servoInput = New-Object System.Windows.Forms.NumericUpDown
$servoInput.Minimum = 0
$servoInput.Maximum = 270
$servoInput.Value = 90
$servoInput.Increment = 5
$servoInput.Location = New-Object System.Drawing.Point(135, 312)
$servoInput.Size = New-Object System.Drawing.Size(75, 26)
$form.Controls.Add($servoInput)

$servoSendButton = New-Object System.Windows.Forms.Button
$servoSendButton.Text = '发送角度'
$servoSendButton.Location = New-Object System.Drawing.Point(225, 311)
$servoSendButton.Size = New-Object System.Drawing.Size(85, 28)
$form.Controls.Add($servoSendButton)

$servoStatusLabel = New-Object System.Windows.Forms.Label
$servoStatusLabel.Text = '未发送'
$servoStatusLabel.Location = New-Object System.Drawing.Point(325, 315)
$servoStatusLabel.Size = New-Object System.Drawing.Size(150, 24)
$form.Controls.Add($servoStatusLabel)

$headingLabel = New-Object System.Windows.Forms.Label
$headingLabel.Text = '航向和左右轮转速：等待小车遥测'
$headingLabel.Location = New-Object System.Drawing.Point(18, 430)
$headingLabel.Size = New-Object System.Drawing.Size(455, 24)
$form.Controls.Add($headingLabel)

$servoKeyLabel = New-Object System.Windows.Forms.Label
$servoKeyLabel.Text = '舵机目标：舵机1 90°  舵机2 90°  舵机3 90°（舵机3限0-270°）'
$servoKeyLabel.Location = New-Object System.Drawing.Point(18, 350)
$servoKeyLabel.Size = New-Object System.Drawing.Size(455, 24)
$form.Controls.Add($servoKeyLabel)

$grabCompleteButton = New-Object System.Windows.Forms.Button
$grabCompleteButton.Text = '抓取完成 - 自主返航'
$grabCompleteButton.Location = New-Object System.Drawing.Point(18, 390)
$grabCompleteButton.Size = New-Object System.Drawing.Size(180, 30)
$grabCompleteButton.Enabled = $false
$form.Controls.Add($grabCompleteButton)

$missionLabel = New-Object System.Windows.Forms.Label
$missionLabel.Text = '等待自主去程'
$missionLabel.Location = New-Object System.Drawing.Point(215, 394)
$missionLabel.Size = New-Object System.Drawing.Size(260, 24)
$form.Controls.Add($missionLabel)

$timer = New-Object System.Windows.Forms.Timer
$timer.Interval = 50

$refreshPorts = {
    $selected = [string]$portCombo.SelectedItem
    $portCombo.Items.Clear()
    $ports = [System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object
    foreach ($name in $ports) {
        [void]$portCombo.Items.Add($name)
    }
    if ($selected -and $portCombo.Items.Contains($selected)) {
        $portCombo.SelectedItem = $selected
    } elseif ($portCombo.Items.Count -gt 0) {
        $portCombo.SelectedIndex = 0
    }
}

$refreshButton.Add_Click($refreshPorts)

$leftServoSendButton.Add_Click({
    $script:servoAngles[0] = [int]$leftServoInput.Value
    $script:pendingServoCommands = @($script:pendingServoCommands + @(@{
        Id = 1
        Angle = $script:servoAngles[0]
    }))
    $leftServoStatusLabel.Text = "已设定舵机1 $($script:servoAngles[0])°"
    $servoKeyLabel.Text = ('舵机目标：舵机1 {0}°  舵机2 {1}°  舵机3 {2}°（舵机3限0-270°）' -f
                           $script:servoAngles[0], $script:servoAngles[1],
                           $script:servoAngles[2])
})

$rightServoSendButton.Add_Click({
    $script:servoAngles[1] = [int]$rightServoInput.Value
    $script:pendingServoCommands = @($script:pendingServoCommands + @(@{
        Id = 2
        Angle = $script:servoAngles[1]
    }))
    $rightServoStatusLabel.Text = "已设定舵机2 $($script:servoAngles[1])°"
    $servoKeyLabel.Text = ('舵机目标：舵机1 {0}°  舵机2 {1}°  舵机3 {2}°（舵机3限0-270°）' -f
                           $script:servoAngles[0], $script:servoAngles[1],
                           $script:servoAngles[2])
})

$servoSendButton.Add_Click({
    $script:servoAngles[2] = [int]$servoInput.Value
    $script:pendingServoCommands = @($script:pendingServoCommands + @(@{
        Id = 3
        Angle = $script:servoAngles[2]
    }))
    $servoStatusLabel.Text = "已设定舵机3 $($script:servoAngles[2])°"
    $servoKeyLabel.Text = ('舵机目标：舵机1 {0}°  舵机2 {1}°  舵机3 {2}°（舵机3限0-270°）' -f
                           $script:servoAngles[0], $script:servoAngles[1],
                           $script:servoAngles[2])
})

$grabCompleteButton.Add_Click({
    if ($null -eq $script:port -or -not $script:port.IsOpen) {
        $missionLabel.Text = '请先连接 VLink'
        return
    }
    if (($script:controllerStatus -band 0x08) -eq 0) {
        $missionLabel.Text = '小车尚未到达抓取等待点'
        return
    }

    try {
        $frame = New-ControlFrame -Action 20 -SpeedRpm 0 -HeadingDeg 0
        $script:port.Write($frame, 0, $frame.Length)
        $script:grabEventSent = $true
        $grabCompleteButton.Enabled = $false
        $missionLabel.Text = '已确认抓取，等待小车自主返航'
    } catch {
        $missionLabel.Text = "发送抓取确认失败：$($_.Exception.Message)"
    }
})

$connectButton.Add_Click({
    if ($null -ne $script:port -and $script:port.IsOpen) {
        $timer.Stop()
        Stop-Control
        $stopError = $null
        try {
            $stopFrame = New-ControlFrame -Action 1 -SpeedRpm 0 -HeadingDeg 0
            $script:port.Write($stopFrame, 0, $stopFrame.Length)
        } catch {
            $stopError = $_.Exception.Message
        }
        $script:port.Close()
        $script:port.Dispose()
        $script:port = $null
        $connectButton.Text = '连接'
        if ($stopError) {
            $statusLabel.Text = "已断开，但停车帧发送失败：$stopError"
        } else {
            $statusLabel.Text = '已断开。'
        }
        $headingLabel.Text = '航向：等待小车遥测'
        return
    }

    if ($null -eq $portCombo.SelectedItem) {
        $statusLabel.Text = '没有可用 COM 口。请确认 AP 的 USB CDC 串口已启用。'
        return
    }

    try {
        $script:port = New-Object System.IO.Ports.SerialPort(
            [string]$portCombo.SelectedItem,
            115200,
            [System.IO.Ports.Parity]::None,
            8,
            [System.IO.Ports.StopBits]::One
        )
        $script:port.Handshake = [System.IO.Ports.Handshake]::None
        $script:port.ReadTimeout = 20
        $script:port.WriteTimeout = 100
        $script:port.Open()
        $script:rxBuffer.Clear()
        $script:hasTelemetry = $false
        $script:headingInitialized = $false
        $script:lastTelemetryAt = [DateTime]::MinValue
        $script:controllerStatus = 0
        $script:grabEventSent = $false
        $script:lastServoKeyAt = [DateTime]::MinValue
        $grabCompleteButton.Enabled = $false
        $missionLabel.Text = '等待自主去程'
        $servoKeyLabel.Text = ('舵机目标：舵机1 {0}°  舵机2 {1}°  舵机3 {2}°（舵机3限0-270°）' -f
                               $script:servoAngles[0], $script:servoAngles[1],
                               $script:servoAngles[2])
        Stop-Control
        $connectButton.Text = '断开'
        $statusLabel.Text = "已连接 $($portCombo.SelectedItem)，等待小车遥测..."
        $timer.Start()
    } catch {
        $script:port = $null
        $portName = [string]$portCombo.SelectedItem
        $statusLabel.Text = "无法打开 $portName；串口可能已被串口助手、其他遥控脚本或调试终端占用。请关闭占用后重新点击连接。"
    }
})

$form.Add_KeyDown({
    param($sender, $eventArgs)
    $key = $eventArgs.KeyCode.ToString()
    if ($script:pressed.ContainsKey($key)) {
        $script:pressed[$key] = $true
        $eventArgs.Handled = $true
        $eventArgs.SuppressKeyPress = $true
    }
})

$form.Add_KeyUp({
    param($sender, $eventArgs)
    $key = $eventArgs.KeyCode.ToString()
    if ($script:pressed.ContainsKey($key)) {
        $script:pressed[$key] = $false
        $eventArgs.Handled = $true
        $eventArgs.SuppressKeyPress = $true
    }
})

$form.Add_Deactivate({
    Stop-Control
})

$timer.Add_Tick({
    if ($null -eq $script:port -or -not $script:port.IsOpen) {
        return
    }

    try {
        Read-Telemetry
        if ($script:pressed.Space) {
            $frame = New-ControlFrame -Action 1 -SpeedRpm 0 -HeadingDeg 0 `
                                     -ForceStop $true
            $script:port.Write($frame, 0, $frame.Length)
            $grabCompleteButton.Enabled = $false
            $missionLabel.Text = '已发送急停；需复位小车'
            return
        }

        if (-not $script:hasTelemetry) {
            $statusLabel.Text = '串口已连接，等待有效遥测；收到遥测后才能安全启动航向控制。'
            return
        }

        if (([DateTime]::UtcNow - $script:lastTelemetryAt).TotalMilliseconds -gt 500) {
            $script:headingInitialized = $false
            Stop-Control
            $grabCompleteButton.Enabled = $false
            $frame = New-ControlFrame -Action 1 -SpeedRpm 0 -HeadingDeg 0
            $script:port.Write($frame, 0, $frame.Length)
            $statusLabel.Text = '遥测已超时，已发送停车指令；恢复遥测后请重新按键。'
            return
        }

        if (($script:controllerStatus -band 0x40) -ne 0) {
            $grabCompleteButton.Enabled = $false
            $missionLabel.Text = '任务已故障停止；需检查后复位'
        } elseif (($script:controllerStatus -band 0x20) -ne 0) {
            $script:grabEventSent = $false
            $script:servoAngles[2] = 128
            $script:pendingServoCommands = @()
            $servoInput.Value = 128
            $servoStatusLabel.Text = '安全区放置角度 128°'
            $servoKeyLabel.Text = ('舵机目标：舵机1 {0}°  舵机2 {1}°  舵机3 {2}°（0-270°）' -f
                                   $script:servoAngles[0], $script:servoAngles[1],
                                   $script:servoAngles[2])
            $grabCompleteButton.Enabled = $false
            $missionLabel.Text = '正在安全区放置物块'
        } elseif (($script:controllerStatus -band 0x10) -ne 0) {
            $script:grabEventSent = $false
            $grabCompleteButton.Enabled = $false
            $missionLabel.Text = '正在自主导航'
        } elseif (($script:controllerStatus -band 0x80) -ne 0) {
            $grabCompleteButton.Enabled = -not $script:grabEventSent
            if ($script:grabEventSent) {
                $missionLabel.Text = '确认已发送，等待自主返航'
            } else {
                $missionLabel.Text = '持续旋转扫描；抓取成功后点击按钮'
            }
        } elseif (($script:controllerStatus -band 0x08) -ne 0) {
            $grabCompleteButton.Enabled = -not $script:grabEventSent
            if ($script:grabEventSent) {
                $missionLabel.Text = '确认已发送，等待返航启动'
            } else {
                $missionLabel.Text = 'VLink手动接近/抓取；成功后点击按钮返航'
            }
        } else {
            $grabCompleteButton.Enabled = $false
            if (-not $script:grabEventSent) {
                $missionLabel.Text = '自主路线运行中'
            }
        }

        $action = [byte]1
        $speed = 0
        $active = $script:pressed.W -or $script:pressed.A -or
                  $script:pressed.S -or $script:pressed.D

        if ($active -and -not $script:pressed.Space) {
            if (-not $script:headingInitialized) {
                $script:targetYaw = $script:currentYaw
                $script:headingInitialized = $true
            }
            $action = [byte]19
            $speedLimit = [int]$speedInput.Value
            if ($script:pressed.W -and -not $script:pressed.S) {
                $speed = $speedLimit
            } elseif ($script:pressed.S -and -not $script:pressed.W) {
                $speed = -$speedLimit
            }

            $turnDirection = 0
            if ($script:pressed.D -and -not $script:pressed.A) {
                $turnDirection = 1
            } elseif ($script:pressed.A -and -not $script:pressed.D) {
                $turnDirection = -1
            }
            if ($invertCheck.Checked) {
                $turnDirection = -$turnDirection
            }

            $script:targetYaw += $turnDirection *
                ([double]$turnInput.Value * $timer.Interval / 1000.0)
            while ($script:targetYaw -gt 180.0) { $script:targetYaw -= 360.0 }
            while ($script:targetYaw -lt -180.0) { $script:targetYaw += 360.0 }
        } else {
            $script:headingInitialized = $false
        }

        $servoCommands = @()
        if (($script:controllerStatus -band 0x08) -ne 0) {
            $servoCommands = @(Get-ServoKeyCommands)
            if ($script:pendingServoCommands.Count -gt 0) {
                $servoCommands = @($servoCommands + $script:pendingServoCommands)
                $script:pendingServoCommands = @()
            }
        }

        $primaryServoCommands = @()
        $extraServoCommands = @()
        for ($i = 0; $i -lt $servoCommands.Count; $i++) {
            if ($i -lt 2) {
                $primaryServoCommands += $servoCommands[$i]
            } else {
                $extraServoCommands += $servoCommands[$i]
            }
        }

        if ($velModeCheck.Checked -and $action -eq [byte]19) {
            # act=30: a = v (mm/s), b = yaw rate (0.1 deg/s)
            $vMms = [int]($speed * 3.1416)
            $wDps = [double]$turnDirection * [double]$turnInput.Value
            $frame = New-ControlFrame -Action 30 -SpeedRpm $vMms `
                                      -HeadingDeg $wDps `
                                      -ServoCommands $primaryServoCommands
        } else {
            $frame = New-ControlFrame -Action $action -SpeedRpm $speed `
                                      -HeadingDeg $script:targetYaw `
                                      -ServoCommands $primaryServoCommands
        }
        $script:port.Write($frame, 0, $frame.Length)
        if ($extraServoCommands.Count -gt 0) {
            $servoFrame = New-ControlFrame -ServoCommands $extraServoCommands `
                                           -IncludeMotionAction $false
            $script:port.Write($servoFrame, 0, $servoFrame.Length)
        }
        if ($servoCommands.Count -gt 0) {
            $leftServoInput.Value = $script:servoAngles[0]
            $rightServoInput.Value = $script:servoAngles[1]
            $servoInput.Value = $script:servoAngles[2]
        }
        $servoKeyLabel.Text = ('舵机目标：舵机1 {0}°  舵机2 {1}°  舵机3 {2}°（0-270°）' -f
                               $script:servoAngles[0], $script:servoAngles[1],
                               $script:servoAngles[2])
        $headingLabel.Text = ('航向 {0:F1}/{1:F1}°  左 {2:F1} 右 {3:F1} RPM  指令 {4}' -f
                              $script:currentYaw, $script:targetYaw,
                              $script:currentLeftRpm, $script:currentRightRpm, $speed)
        $statusLabel.Text = "已连接 $($portCombo.SelectedItem)。"
    } catch {
        $timer.Stop()
        Stop-Control
        $statusLabel.Text = "串口通信中断：$($_.Exception.Message)"
        $connectButton.Text = '连接'
        try {
            $script:port.Close()
            $script:port.Dispose()
        } catch {
        }
        $script:port = $null
    }
})

$form.Add_FormClosing({
    $timer.Stop()
    Stop-Control
    if ($null -ne $script:port) {
        try {
            if ($script:port.IsOpen) {
                $stopFrame = New-ControlFrame -Action 1 -SpeedRpm 0 -HeadingDeg 0
                $script:port.Write($stopFrame, 0, $stopFrame.Length)
                $script:port.Close()
            }
            $script:port.Dispose()
        } catch {
        }
    }
})

& $refreshPorts
$timer.Start()
[void][System.Windows.Forms.Application]::Run($form)
