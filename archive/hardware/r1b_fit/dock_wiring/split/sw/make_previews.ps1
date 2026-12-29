param([Parameter(Mandatory = $true)][string]$Folder)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
$inputs = @(Get-ChildItem -LiteralPath $Folder -Filter '*.bmp' -File)
if ($inputs.Count -eq 0) { throw 'No saved SOLIDWORKS views.' }
foreach ($file in $inputs) {
    $png = [System.IO.Path]::ChangeExtension($file.FullName, '.png')
    $view = [System.Drawing.Bitmap]::FromFile($file.FullName)
    try {
        $view.Save($png, [System.Drawing.Imaging.ImageFormat]::Png)
    } finally {
        $view.Dispose()
    }
}
Write-Output ("Converted {0} SOLIDWORKS views." -f $inputs.Count)
