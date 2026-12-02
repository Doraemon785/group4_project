"""Launch native GUI applications independently of a parent Snap IDE."""
import os


def native_gui_environment(source=None):
    original=dict(os.environ if source is None else source)
    hints={'GIO_LAUNCHED_DESKTOP_FILE','GIO_LAUNCHED_DESKTOP_FILE_PID',
           'GIO_MODULE_DIR','CHROME_DESKTOP','BAMF_DESKTOP_FILE_HINT',
           'DESKTOP_STARTUP_ID','WINDOWID','LOCPATH','GTK_PATH',
           'GTK_EXE_PREFIX','GTK_MODULES'}
    result={key:value for key,value in original.items()
            if key not in hints and not key.startswith('SNAP')
            and not key.endswith('_VSCODE_SNAP_ORIG')}
    for key in ['XDG_DATA_DIRS','XDG_CONFIG_DIRS']:
        if key+'_VSCODE_SNAP_ORIG' in original:
            result[key]=original[key+'_VSCODE_SNAP_ORIG']
    if 'SNAP' in original:
        # Native Qt loads the host GNOME schemas and GTK input modules.
        for key in ('GSETTINGS_SCHEMA_DIR', 'GTK_IM_MODULE_FILE'):
            if key+'_VSCODE_SNAP_ORIG' in original:
                result[key] = original[key+'_VSCODE_SNAP_ORIG']
            elif any(part in result.get(key, '').split('/') for part in ('snap', 'snapd')):
                result.pop(key, None)
    return result
