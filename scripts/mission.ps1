param(
    [Parameter(Mandatory = $true, Position = 0)]
    [ValidateSet('start', 'pause', 'resume', 'stop')]
    [string]$Command,
    [string]$Workspace = '/opt/autonomous_cleaner_ws'
)

# Forward slashes preserve the path through Windows PowerShell 5.1 and WSL.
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
& wsl.exe -d Ubuntu-22.04 -u root --exec env "CLEANER_WS=$Workspace" bash "$linuxScripts/mission.sh" $Command
exit $LASTEXITCODE
