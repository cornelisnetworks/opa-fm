# BEGIN_ICS_COPYRIGHT8 ****************************************
#
# Copyright (c) 2015-2020, Intel Corporation
# Copyright (c) 2020-2021, Cornelis Networks, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#     * Redistributions of source code must retain the above copyright notice,
#       this list of conditions and the following disclaimer.
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#     * Neither the name of Cornelis Networks nor the names of its contributors
#       may be used to endorse or promote products derived from this software
#       without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
#
# END_ICS_COPYRIGHT8   ****************************************
# Makefile for OPENIB_HOST Project

# Include Make Control Settings
include $(TL_DIR)/$(PROJ_FILE_DIR)/Makesettings.project

# default target for project level makefile is stage
stage::
#prepfiles:: prepfiles_global
clobber::
ALL:: ff_files fm_files

BSP_SPECIFIC_DIRS=

#=============================================================================#
# Definitions:
#-----------------------------------------------------------------------------#

# Name of SubProjects
DS_SUBPROJECTS	= 
# name of executable or downloadable image
EXECUTABLE		= # 
# list of sub directories to build


DIRS			= \

# C files (.c)
CFILES			= \
				# Add more c files here
# C++ files (.cpp)
CCFILES			= \
				# Add more cpp files here
# lex files (.lex)
LFILES			= \
				# Add more lex files here
# archive library files (basename, $ARFILES will add MOD_LIB_DIR/prefix and suffix)
LIBFILES = 
# Windows Resource Files (.rc)
RSCFILES		=
# Windows IDL File (.idl)
IDLFILE			=
# Windows Linker Module Definitions (.def) file for dll's
DEFFILE			=
# targets to build during INCLUDES phase (add public includes here)
INCLUDE_TARGETS	= \
				# Add more h hpp files here
# Non-compiled files
MISC_FILES		= 
# all source files
SOURCES			= $(CFILES) $(CCFILES) $(LFILES) $(RSCFILES) $(IDLFILE)
# Source files to include in DSP File
DSP_SOURCES		= $(INCLUDE_TARGETS) $(SOURCES) $(MISC_FILES) \
				  $(RSCFILES) $(DEFFILE) $(MAKEFILE) Makerules.project 
# all object files
OBJECTS			= $(CFILES:.c=$(OBJ_SUFFIX)) $(CCFILES:.cpp=$(OBJ_SUFFIX)) \
				  $(LFILES:.lex=$(OBJ_SUFFIX))
RSCOBJECTS		= $(RSCFILES:.rc=$(RES_SUFFIX))
# targets to build during LIBS phase
LIB_TARGETS_IMPLIB	=
LIB_TARGETS_ARLIB	= 
LIB_TARGETS_EXP		= $(LIB_TARGETS_IMPLIB:$(ARLIB_SUFFIX)=$(EXP_SUFFIX))
LIB_TARGETS_MISC	= 
# targets to build during CMDS phase
CMD_TARGETS_SHLIB	= 
CMD_TARGETS_EXE		= $(EXECUTABLE)
CMD_TARGETS_MISC	=
# files to remove during clean phase
CLEAN_TARGETS_MISC	=  
CLEAN_TARGETS		= $(OBJECTS) $(RSCOBJECTS) $(IDL_TARGETS) $(CLEAN_TARGETS_MISC)
# other files to remove during clobber phase
CLOBBER_TARGETS_MISC= comp_ff_of_prereq_RHEL77.pl \
					comp_ff_of_prereq_RHEL78.pl \
					comp_ff_of_prereq_RHEL8.pl \
					comp_ff_of_prereq_RHEL81.pl \
					comp_ff_of_prereq_RHEL82.pl \
					comp_ff_of_prereq_RHEL83.pl \
					comp_ff_of_prereq_RHEL84.pl \
					comp_ff_of_prereq_RHEL85.pl \
					comp_ff_of_prereq_RHEL86.pl \
					comp_ff_of_prereq_RHEL810.pl \
					comp_ff_of_prereq_RHEL9.pl \
					comp_ff_of_prereq_RHEL92.pl \
					comp_ff_of_prereq_RHEL93.pl \
					comp_ff_of_prereq_RHEL94.pl \
					comp_ff_of_prereq_RHEL95.pl \
					comp_ff_of_prereq_RHEL96.pl \
					comp_ff_of_prereq_RHEL97.pl \
					comp_ff_of_prereq_RHEL98.pl \
					comp_ff_of_prereq_RHEL99.pl \
					comp_ff_of_prereq_RHEL10.pl \
					comp_ff_of_prereq_RHEL101.pl \
					comp_ff_of_prereq_RHEL102.pl \
					comp_ff_of_prereq_RHEL103.pl \
					comp_ff_of_prereq_SLES123.pl \
					comp_ff_of_prereq_SLES124.pl \
					comp_ff_of_prereq_SLES15.pl \
					comp_ff_of_prereq_SLES151.pl \
					comp_ff_of_prereq_SLES152.pl \
					comp_ff_of_prereq_SLES153.pl \
					comp_ff_of_prereq_SLES154.pl \
					comp_ff_of_prereq_SLES157.pl \
					comp_ff_of_prereq_SLES16.pl \
					comp_ff_of_prereq_SLES161.pl \
					comp_fm_prereq_RHEL77.pl \
					comp_fm_prereq_RHEL8.pl \
					comp_fm_prereq_RHEL81.pl \
					comp_fm_prereq_RHEL82.pl \
					comp_fm_prereq_RHEL83.pl \
					comp_fm_prereq_RHEL84.pl \
					comp_fm_prereq_RHEL85.pl \
					comp_fm_prereq_RHEL86.pl \
					comp_fm_prereq_RHEL810.pl \
					comp_fm_prereq_RHEL9.pl \
					comp_fm_prereq_RHEL92.pl \
					comp_fm_prereq_RHEL93.pl \
					comp_fm_prereq_RHEL94.pl \
					comp_fm_prereq_RHEL95.pl \
					comp_fm_prereq_RHEL96.pl \
					comp_fm_prereq_RHEL97.pl \
					comp_fm_prereq_RHEL98.pl \
					comp_fm_prereq_RHEL99.pl \
					comp_fm_prereq_RHEL10.pl \
					comp_fm_prereq_RHEL101.pl \
					comp_fm_prereq_RHEL102.pl \
					comp_fm_prereq_RHEL103.pl \
					comp_fm_prereq_SLES123.pl \
					comp_fm_prereq_SLES124.pl \
					comp_fm_prereq_SLES15.pl \
					comp_fm_prereq_SLES151.pl \
					comp_fm_prereq_SLES152.pl \
					comp_fm_prereq_SLES153.pl \
					comp_fm_prereq_SLES154.pl \
					comp_fm_prereq_SLES157.pl \
					comp_fm_prereq_SLES16.pl \
					comp_fm_prereq_SLES161.pl
# sub-directory to install to within bin
BIN_SUBDIR		= 
# sub-directory to install to within include
INCLUDE_SUBDIR		=

# Additional Settings
#CLOCALDEBUG	= User defined C debugging compilation flags [Empty]
#CCLOCALDEBUG	= User defined C++ debugging compilation flags [Empty]
#CLOCAL	= User defined C flags for compiling [Empty]
#CCLOCAL	= User defined C++ flags for compiling [Empty]
#BSCLOCAL	= User flags for Browse File Builder [Empty]
#DEPENDLOCAL	= user defined makedepend flags [Empty]
#LINTLOCAL	= User defined lint flags [Empty]
#LOCAL_INCLUDE_DIRS	= User include directories to search for C/C++ headers [Empty]
#LDLOCAL	= User defined C flags for linking [Empty]
#IMPLIBLOCAL	= User flags for Object Lirary Manager [Empty]
#MIDLLOCAL	= User flags for IDL compiler [Empty]
#RSCLOCAL	= User flags for resource compiler [Empty]
#LOCALDEPLIBS	= User libraries to include in dependencies [Empty]
#LOCALLIBS		= User libraries to use when linking [Empty]
#				(in addition to LOCALDEPLIBS)
#LOCAL_LIB_DIRS	= User library directories for libpaths [Empty]

LOCALDEPLIBS = 

FF_FILES = comp_ff_of_prereq_RHEL77.pl \
	comp_ff_of_prereq_RHEL78.pl \
	comp_ff_of_prereq_RHEL8.pl \
	comp_ff_of_prereq_RHEL81.pl \
	comp_ff_of_prereq_RHEL82.pl \
	comp_ff_of_prereq_RHEL83.pl \
	comp_ff_of_prereq_RHEL84.pl \
	comp_ff_of_prereq_RHEL85.pl \
	comp_ff_of_prereq_RHEL86.pl \
	comp_ff_of_prereq_RHEL810.pl \
	comp_ff_of_prereq_RHEL9.pl \
	comp_ff_of_prereq_RHEL92.pl \
	comp_ff_of_prereq_RHEL93.pl \
	comp_ff_of_prereq_RHEL94.pl \
	comp_ff_of_prereq_RHEL95.pl \
	comp_ff_of_prereq_RHEL96.pl \
	comp_ff_of_prereq_RHEL97.pl \
	comp_ff_of_prereq_RHEL98.pl \
	comp_ff_of_prereq_RHEL99.pl \
	comp_ff_of_prereq_RHEL10.pl \
	comp_ff_of_prereq_RHEL101.pl \
	comp_ff_of_prereq_RHEL102.pl \
	comp_ff_of_prereq_RHEL103.pl \
	comp_ff_of_prereq_SLES123.pl \
	comp_ff_of_prereq_SLES124.pl \
	comp_ff_of_prereq_SLES15.pl \
	comp_ff_of_prereq_SLES151.pl \
	comp_ff_of_prereq_SLES152.pl \
	comp_ff_of_prereq_SLES153.pl \
	comp_ff_of_prereq_SLES154.pl \
	comp_ff_of_prereq_SLES157.pl \
	comp_ff_of_prereq_SLES16.pl \
	comp_ff_of_prereq_SLES161.pl
FM_FILES = comp_fm_prereq_RHEL77.pl \
	comp_fm_prereq_RHEL78.pl \
	comp_fm_prereq_RHEL8.pl \
	comp_fm_prereq_RHEL81.pl \
	comp_fm_prereq_RHEL82.pl \
	comp_fm_prereq_RHEL83.pl \
	comp_fm_prereq_RHEL84.pl \
	comp_fm_prereq_RHEL85.pl \
	comp_fm_prereq_RHEL86.pl \
	comp_fm_prereq_RHEL810.pl \
	comp_fm_prereq_RHEL9.pl \
	comp_fm_prereq_RHEL92.pl \
	comp_fm_prereq_RHEL93.pl \
	comp_fm_prereq_RHEL94.pl \
	comp_fm_prereq_RHEL95.pl \
	comp_fm_prereq_RHEL96.pl \
	comp_fm_prereq_RHEL97.pl \
	comp_fm_prereq_RHEL98.pl \
	comp_fm_prereq_RHEL99.pl \
	comp_fm_prereq_RHEL10.pl \
	comp_fm_prereq_RHEL101.pl \
	comp_fm_prereq_RHEL102.pl \
	comp_fm_prereq_RHEL103.pl \
	comp_fm_prereq_SLES123.pl \
	comp_fm_prereq_SLES124.pl \
	comp_fm_prereq_SLES15.pl \
	comp_fm_prereq_SLES151.pl \
	comp_fm_prereq_SLES152.pl \
	comp_fm_prereq_SLES153.pl \
	comp_fm_prereq_SLES154.pl \
	comp_fm_prereq_SLES157.pl \
	comp_fm_prereq_SLES16.pl \
	comp_fm_prereq_SLES161.pl

# Include Make Rules definitions and rules
include $(TL_DIR)/$(PROJ_FILE_DIR)/Makerules.project

#=============================================================================#
# Overrides:
#-----------------------------------------------------------------------------#
#CCOPT			=	# C++ optimization flags, default lets build config decide
#COPT			=	# C optimization flags, default lets build config decide
#SUBSYSTEM = Subsystem to build for (none, console or windows) [none]
#					 (Windows Only)
#USEMFC	= How Windows MFC should be used (none, static, shared, no_mfc) [none]
#				(Windows Only)
#=============================================================================#

#=============================================================================#
# Rules:
#-----------------------------------------------------------------------------#
# process Sub-directories
include $(TL_DIR)/Makerules/Maketargets.toplevel

# build cmds and libs
include $(TL_DIR)/Makerules/Maketargets.build

# install for includes, libs and cmds phases
include $(TL_DIR)/Makerules/Maketargets.install

# install for stage phase
include $(TL_DIR)/Makerules/Maketargets.stage

ff_files: $(FF_FILES)

fm_files: $(FM_FILES)

clobber_pl_files:
	rm -f $(FF_FILES) $(FM_FILES)

STAGE::

CLOBBER::

#=============================================================================#

#=============================================================================#
# DO NOT DELETE THIS LINE -- make depend depends on it.
#=============================================================================#
