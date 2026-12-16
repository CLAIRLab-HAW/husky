# Local updates with Ansible

Use this playbook for a previously provisioned A200 during maintenance. It runs locally on the robot.
The [provisioning installer](../install-clearpath-custom-setup.sh) still handles first installation, OS packages,
network, bootloader, udev, clock, Bluetooth, Cockpit, driver provisioning, retired files and service enablement.
Use it to add or remove components. The playbook only updates existing destinations.

## Procedure

Use the robot account, reviewed local checkouts of both repositories and a Python 3.12 environment.
The controller needs sudo for the copy, inspection and systemd tasks. Never run the playbook itself under sudo.
The playbook does not pull repositories. Updating the checkout separately can trigger the Clearpath file watcher
when robot.yaml changes. Plan those updates separately in a maintenance window.

```bash
cd ~/husky/setup/ansible
python3 -m venv ~/.venvs/husky-ansible
source ~/.venvs/husky-ansible/bin/activate
python -m pip install -r requirements.txt
ansible-playbook -i localhost, update.yml --syntax-check
ansible-playbook -i localhost, update.yml -K --check --diff
```

Review the diff. Pick one command for the maintenance run.

```bash
# Refresh installed scripts, wrappers, units and drop-ins only
ansible-playbook -i localhost, update.yml -K

# Also rebuild tools and the selected Husky ROS packages, e.g. after changing husky_ur_state
ansible-playbook -i localhost, update.yml -K -e rebuild=true
```

The optional build always runs when requested. Check mode skips builds, actual copy validation,
systemd verification and daemon reload. Repeat the check without rebuilding to detect remaining drift.
No service is started, stopped, enabled or restarted. Running processes can retain old code.
Scheduled jobs can consume changed files immediately. Activation is a separate maintenance step.

## Failure behavior

The preflight checks the robot.yaml target, workspaces, arm files, source syntax, template tokens and installed groups.
It requires the RG6 sources under ~/tools/src, even when the bridge is not installed. The playbook uses those
sources directly. Provisioning can prefer a previously built copy, so compare both checkouts if verification differs.
The update rejects symlink destinations. It does not repair missing groups or change the robot.yaml link.

Ansible replaces each file individually with backups on content changes. It validates sudoers with visudo.
After copying, systemd-analyze verifies the selected units before daemon reload. A failed run can leave a partial
update on disk. Inspect the failed task and backups, correct the source or restore the previous files and rerun.
There is no automatic rollback of files, ownership or build outputs.

## Tests

The Python tests compare all 25 Husky paths and contents against the provisioning installer for the shipped config.
CI runs smoke.yml as an unprivileged user in a temporary directory, including a second run and a drift check.
It does not exercise real systemd, sudoers validation, the separate tools checkout or ROS builds.
