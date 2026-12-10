"""Explicit module paths; callers retain hardware-stub include precedence."""
MODULE_DIRS = ['Core/Modules/app', 'Core/Modules/bench', 'Core/Modules/chassis', 'Core/Modules/control', 'Core/Modules/imu', 'Core/Modules/motor']
def module_include_flags(root):
    """Return only module include flags, leaving stub/Core order to the caller."""
    return [part for d in MODULE_DIRS for part in ("-I",str(root/d))]
def source_path(root,name):
    """Resolve exactly one current implementation by filename."""
    found=list((root/"Core/Modules").rglob(name))
    if len(found)!=1:raise ValueError((name,found))
    return found[0]
