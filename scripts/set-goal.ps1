param(
    [Parameter(Mandatory = $true, Position = 0)]
    [double]$X,
    [Parameter(Mandatory = $true, Position = 1)]
    [double]$Y,
    [Parameter(Position = 2)]
    [double]$Yaw = 0.0,
    [string]$Workspace = '/opt/autonomous_cleaner_ws'
)

# WSL's command parser treats backslashes as escapes in Windows PowerShell 5.1.
$windowsScripts = $PSScriptRoot.Replace('\', '/')
$pathOutput = @(& wsl.exe -d Ubuntu-22.04 -u root --exec wslpath -a -u $windowsScripts 2>&1)
if ($LASTEXITCODE -ne 0) {
    throw ('Could not resolve the scripts directory in WSL: ' + ($pathOutput -join ' '))
}
$linuxScripts = [string]($pathOutput | Select-Object -Last 1)
if ([string]::IsNullOrWhiteSpace($linuxScripts)) {
    throw 'WSL returned an empty scripts directory.'
}
$linuxScripts = $linuxScripts.Trim()
$culture = [System.Globalization.CultureInfo]::InvariantCulture
$goalX = $X.ToString($culture)
$goalY = $Y.ToString($culture)
$goalYaw = $Yaw.ToString($culture)
& wsl.exe -d Ubuntu-22.04 -u root --exec env "CLEANER_WS=$Workspace" bash "$linuxScripts/set-goal.sh" $goalX $goalY $goalYaw
exit $LASTEXITCODE
