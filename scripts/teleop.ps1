[CmdletBinding(PositionalBinding = $false)]
param(
    [string]$Workspace = '/opt/autonomous_cleaner_ws',
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$TeleopArgs
)

# Run this in an interactive PowerShell / Windows Terminal window.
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
& wsl.exe -d Ubuntu-22.04 -u root --exec env "CLEANER_WS=$Workspace" bash "$linuxScripts/teleop.sh" @TeleopArgs
exit $LASTEXITCODE
