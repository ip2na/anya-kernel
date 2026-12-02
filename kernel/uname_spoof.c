// SPDX-License-Identifier: GPL-2.0
/*
 * Per-process uname() spoofing (release + version).
 *
 * Proses target (cocok lewat comm atau prefix cmdline, parent chain
 * dijalankan sampai US_WALK_DEPTH level) menerima release/version stock.
 * Proses lain tetap melihat kernel asli.
 *
 * Runtime config: /sys/kernel/uname_spoof/{enabled,release,version,targets}
 *
 * Diadaptasi dari nekoshirro/platform_kernel_xiaomi_marble@54264c9.
 */
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/mm.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/sched/task.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/utsname.h>
#include <linux/uname_spoof.h>

#define US_MAX_TARGETS	16
#define US_TARGET_LEN	96
#define US_WALK_DEPTH	3

static DEFINE_SPINLOCK(us_lock);
static bool us_enabled = true;
static char us_release[__NEW_UTS_LEN + 1] = CONFIG_UNAME_SPOOF_RELEASE;
static char us_version[__NEW_UTS_LEN + 1] = CONFIG_UNAME_SPOOF_VERSION;
static char us_targets[US_MAX_TARGETS][US_TARGET_LEN] = {
	"com.google.android.gms.unstable",
	"com.google.android.apps.messaging",
	"com.google.android.apps.walletnfcrel",
	"zygote64",
};
static int us_nr_targets = 4;

static size_t us_read_cmdline(struct task_struct *t, char *buf, size_t size)
{
	struct mm_struct *mm;
	unsigned long start, end;
	size_t len = 0;
	int got;

	buf[0] = '\0';
	mm = get_task_mm(t);
	if (!mm)
		return 0;

	spin_lock(&mm->arg_lock);
	start = mm->arg_start;
	end = mm->arg_end;
	spin_unlock(&mm->arg_lock);

	if (end > start) {
		len = min_t(unsigned long, end - start, size - 1);
		got = access_process_vm(t, start, buf, len, FOLL_FORCE);
		len = got > 0 ? got : 0;
	}
	mmput(mm);
	buf[len] = '\0';
	return len;
}

static bool us_task_matches(struct task_struct *t)
{
	char cmdline[US_TARGET_LEN];
	char comm[TASK_COMM_LEN];
	bool hit = false;
	size_t clen;
	int i;

	if (t->flags & PF_KTHREAD)
		return false;

	get_task_comm(comm, t);
	clen = us_read_cmdline(t, cmdline, sizeof(cmdline));

	spin_lock(&us_lock);
	for (i = 0; i < us_nr_targets && !hit; i++) {
		const char *tg = us_targets[i];
		size_t tl = strlen(tg);

		if (!tl)
			continue;
		/* cmdline prefix: nama proses Android penuh */
		if (clen && !strncmp(cmdline, tg, tl)) {
			hit = true;
			continue;
		}
		/* comm dipotong 15 char, Android memakai ekor nama proses */
		if (!strcmp(comm, tl >= TASK_COMM_LEN ?
			    tg + tl - (TASK_COMM_LEN - 1) : tg))
			hit = true;
	}
	spin_unlock(&us_lock);

	return hit;
}

static bool us_should_spoof(void)
{
	struct task_struct *t, *p;
	bool hit = false;
	int depth;

	if (!READ_ONCE(us_enabled) || in_interrupt())
		return false;

	rcu_read_lock();
	t = current;
	get_task_struct(t);
	rcu_read_unlock();

	for (depth = 0; depth <= US_WALK_DEPTH && t; depth++) {
		if (us_task_matches(t)) {
			hit = true;
			break;
		}
		rcu_read_lock();
		p = rcu_dereference(t->real_parent);
		if (p && p != t && task_pid_nr(p) > 1)
			get_task_struct(p);
		else
			p = NULL;
		rcu_read_unlock();
		put_task_struct(t);
		t = p;
	}
	if (t)
		put_task_struct(t);

	return hit;
}

int uname_spoof_apply(char __user *release, char __user *version)
{
	char rel[__NEW_UTS_LEN + 1] = {};
	char ver[__NEW_UTS_LEN + 1] = {};

	if (!us_should_spoof())
		return 0;

	spin_lock(&us_lock);
	strscpy(rel, us_release, sizeof(rel));
	strscpy(ver, us_version, sizeof(ver));
	spin_unlock(&us_lock);

	if (rel[0] && copy_to_user(release, rel, sizeof(rel)))
		return -EFAULT;
	if (ver[0] && copy_to_user(version, ver, sizeof(ver)))
		return -EFAULT;
	return 0;
}

/* ---- sysfs ---- */

static ssize_t enabled_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(us_enabled));
}

static ssize_t enabled_store(struct kobject *kobj, struct kobj_attribute *attr,
			     const char *buf, size_t count)
{
	bool v;

	if (kstrtobool(buf, &v))
		return -EINVAL;
	WRITE_ONCE(us_enabled, v);
	return count;
}

static ssize_t us_str_show(char *dst, char *buf)
{
	ssize_t ret;

	spin_lock(&us_lock);
	ret = sysfs_emit(buf, "%s\n", dst);
	spin_unlock(&us_lock);
	return ret;
}

static ssize_t us_str_store(char *dst, const char *buf, size_t count)
{
	char tmp[__NEW_UTS_LEN + 1];
	char *s;

	if (count > __NEW_UTS_LEN + 1)
		return -E2BIG;
	strscpy(tmp, buf, sizeof(tmp));
	s = strim(tmp);

	spin_lock(&us_lock);
	strscpy(dst, s, __NEW_UTS_LEN + 1);
	spin_unlock(&us_lock);
	return count;
}

static ssize_t release_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	return us_str_show(us_release, buf);
}

static ssize_t release_store(struct kobject *kobj, struct kobj_attribute *attr,
			     const char *buf, size_t count)
{
	return us_str_store(us_release, buf, count);
}

static ssize_t version_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	return us_str_show(us_version, buf);
}

static ssize_t version_store(struct kobject *kobj, struct kobj_attribute *attr,
			     const char *buf, size_t count)
{
	return us_str_store(us_version, buf, count);
}

static ssize_t targets_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	ssize_t len = 0;
	int i;

	spin_lock(&us_lock);
	for (i = 0; i < us_nr_targets; i++)
		len += sysfs_emit_at(buf, len, "%s\n", us_targets[i]);
	spin_unlock(&us_lock);
	return len;
}

/* Tulis daftar target dipisah newline/spasi/koma; menggantikan seluruh list. */
static ssize_t targets_store(struct kobject *kobj, struct kobj_attribute *attr,
			     const char *buf, size_t count)
{
	char (*tmp)[US_TARGET_LEN];
	char *copy, *cur, *tok;
	int n = 0;

	tmp = kcalloc(US_MAX_TARGETS, US_TARGET_LEN, GFP_KERNEL);
	copy = kstrndup(buf, count, GFP_KERNEL);
	if (!tmp || !copy) {
		kfree(tmp);
		kfree(copy);
		return -ENOMEM;
	}

	cur = copy;
	while ((tok = strsep(&cur, " \t\n,")) != NULL) {
		if (!*tok)
			continue;
		if (n >= US_MAX_TARGETS || strlen(tok) >= US_TARGET_LEN) {
			kfree(tmp);
			kfree(copy);
			return -E2BIG;
		}
		strscpy(tmp[n++], tok, US_TARGET_LEN);
	}

	spin_lock(&us_lock);
	memset(us_targets, 0, sizeof(us_targets));
	memcpy(us_targets, tmp, n * US_TARGET_LEN);
	us_nr_targets = n;
	spin_unlock(&us_lock);

	kfree(copy);
	kfree(tmp);
	return count;
}

static struct kobj_attribute enabled_attr = __ATTR(enabled, 0644, enabled_show, enabled_store);
static struct kobj_attribute release_attr = __ATTR(release, 0644, release_show, release_store);
static struct kobj_attribute version_attr = __ATTR(version, 0644, version_show, version_store);
static struct kobj_attribute targets_attr = __ATTR(targets, 0644, targets_show, targets_store);

static struct attribute *us_attrs[] = {
	&enabled_attr.attr,
	&release_attr.attr,
	&version_attr.attr,
	&targets_attr.attr,
	NULL,
};

static const struct attribute_group us_attr_group = {
	.attrs = us_attrs,
};

static int __init uname_spoof_init(void)
{
	struct kobject *kobj;

	kobj = kobject_create_and_add("uname_spoof", kernel_kobj);
	if (!kobj)
		return -ENOMEM;
	if (sysfs_create_group(kobj, &us_attr_group))
		kobject_put(kobj);
	return 0;
}
late_initcall(uname_spoof_init);
